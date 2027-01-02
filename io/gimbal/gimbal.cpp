#include "gimbal.hpp"

#include "tools/exiter.hpp"
#include "tools/logger.hpp"
#include "tools/math_tools.hpp"
#include "tools/yaml.hpp"

using namespace std::chrono_literals;

namespace io
{
namespace
{
const char * order_name(tools::CrcByteOrder order)
{
  return order == tools::CrcByteOrder::Big ? "big" : "little";
}
}  // namespace

Gimbal::Gimbal(const std::string & config_path)
{
  auto yaml = tools::load(config_path);
  auto com_port = tools::read<std::string>(yaml, "com_port");

  // ---- 与电控的约定差异：集中在这里显式读取，不再散到业务代码里 ----

  // CRC 写进帧尾两字节的顺序：
  //   little —— 把 CRC 塞进 packed 结构体再整体发送（x86 / ARM 的自然结果）
  //   big    —— 逐字节按高字节优先拼帧
  auto crc_order_str = tools::read<std::string>(yaml, "crc_byte_order", "little");
  if (crc_order_str == "big" || crc_order_str == "Big") {
    crc_order_ = tools::CrcByteOrder::Big;
  } else if (crc_order_str == "little" || crc_order_str == "Little") {
    crc_order_ = tools::CrcByteOrder::Little;
  } else {
    tools::logger()->warn(
      "[Gimbal] 无法识别的 crc_byte_order '{}'，按 little 处理（可选 little / big）",
      crc_order_str);
    crc_order_ = tools::CrcByteOrder::Little;
  }

  // pitch 的正负：有的电控把抬头当负方向，用 -1 翻过来
  pitch_sign_ = tools::read<int>(yaml, "pitch_sign", 1) < 0 ? -1.0f : 1.0f;

  try {
    serial_.setPort(com_port);
    serial_.setTimeout(20, 20, 0, 0, 0);
    serial_.open();
  } catch (const std::exception & e) {
    tools::logger()->error("[Gimbal] Failed to open serial: {}", e.what());
    exit(1);
  }

  // 在等第一帧之前就把这台机器"和电控对过哪些约定"打出来，
  // 免得电控没上电时看不到任何信息
  tools::logger()->info(
    "[Gimbal] 协议={}, crc_byte_order={}, pitch_sign={}, 偏置={}, 导航通道={}", GimbalProtocol::name(),
    order_name(crc_order_), pitch_sign_ > 0 ? 1 : -1,
    GimbalProtocol::has_offset ? "带" : "不带", GimbalProtocol::has_nav ? "有" : "无");

  thread_ = std::thread(&Gimbal::read_thread, this);

  // 等待第一帧姿态。电控没上电时这里会一直等，若用无超时的 pop 会卡在构造函数里，
  // 主循环还没开始，Ctrl+C 也无法退出，所以必须带超时并响应退出请求
  tools::logger()->info("[Gimbal] 等待电控首帧...");
  std::tuple<Eigen::Quaterniond, std::chrono::steady_clock::time_point> first;
  bool got_first = false;
  while (!got_first) {
    if (queue_.pop(first, 100ms)) {
      got_first = true;
      break;
    }
    if (tools::exit_requested()) break;
  }

  if (got_first)
    tools::logger()->info("[Gimbal] First q received.");
  else
    tools::logger()->warn("[Gimbal] 未收到首帧（退出请求或电控未上电），继续运行");
}

Gimbal::~Gimbal()
{
  quit_ = true;
  if (thread_.joinable()) thread_.join();
  serial_.close();
}

GimbalMode Gimbal::mode() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return mode_;
}

GimbalState Gimbal::state() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return state_;
}

std::string Gimbal::str(GimbalMode mode) const
{
  switch (mode) {
    case GimbalMode::IDLE:
      return "IDLE";
    case GimbalMode::AUTO_AIM:
      return "AUTO_AIM";
    case GimbalMode::SMALL_BUFF:
      return "SMALL_BUFF";
    case GimbalMode::BIG_BUFF:
      return "BIG_BUFF";
    default:
      return "INVALID";
  }
}

Eigen::Quaterniond Gimbal::q(std::chrono::steady_clock::time_point t)
{
  while (true) {
    // 用带超时的弹出：电控断连时不会永久阻塞，退出请求能被及时响应
    std::tuple<Eigen::Quaterniond, std::chrono::steady_clock::time_point> a;
    if (!queue_.pop(a, 20ms)) {
      if (quit_ || tools::exit_requested()) return last_q_;
      continue;
    }
    auto [q_a, t_a] = a;

    std::tuple<Eigen::Quaterniond, std::chrono::steady_clock::time_point> b;
    if (!queue_.front(b, 20ms)) {
      if (quit_ || tools::exit_requested()) return last_q_;
      continue;
    }
    auto [q_b, t_b] = b;

    auto t_ab = tools::delta_time(t_a, t_b);
    auto t_ac = tools::delta_time(t_a, t);
    auto k = t_ac / t_ab;
    Eigen::Quaterniond q_c = q_a.slerp(k, q_b).normalized();
    if (t < t_a) return q_c;
    if (!(t_a < t && t <= t_b)) continue;

    last_q_ = q_c;
    return q_c;
  }
}

void Gimbal::send(const GimbalCommand & cmd)
{
  // 内部约定（抬头为正）→ 这块电控的实际约定
  GimbalCommand adj = cmd;
  adj.pitch *= pitch_sign_;
  adj.pitch_vel *= pitch_sign_;
  adj.pitch_acc *= pitch_sign_;

  uint8_t frame[GimbalProtocol::max_frame_size];
  GimbalProtocol::tx_encode(adj, frame, crc_order_);
  write_frame(frame, GimbalProtocol::tx_frame_size);
}

void Gimbal::send(
  bool control, bool fire, float yaw, float yaw_vel, float yaw_acc, float pitch, float pitch_vel,
  float pitch_acc, uint8_t stance, uint8_t side_turn, bool scan)
{
  GimbalCommand cmd;
  cmd.control = control;
  cmd.fire = fire;
  cmd.yaw = yaw;
  cmd.yaw_vel = yaw_vel;
  cmd.yaw_acc = yaw_acc;
  cmd.pitch = pitch;
  cmd.pitch_vel = pitch_vel;
  cmd.pitch_acc = pitch_acc;
  cmd.stance = stance;
  cmd.side_turn = side_turn;
  cmd.scan = scan;
  send(cmd);
}

const RxFrameSpec * Gimbal::find_rx_frame(uint8_t head0)
{
  for (size_t i = 0; i < GimbalProtocol::rx_frame_count; ++i) {
    if (GimbalProtocol::rx_frames[i].head0 == head0) return &GimbalProtocol::rx_frames[i];
  }
  return nullptr;
}

bool Gimbal::read(uint8_t * buffer, size_t size)
{
  try {
    return serial_.read(buffer, size) == size;
  } catch (const std::exception & e) {
    // tools::logger()->warn("[Gimbal] Failed to read serial: {}", e.what());
    return false;
  }
}

void Gimbal::write_frame(const uint8_t * frame, size_t size)
{
  std::lock_guard<std::mutex> lock(serial_mutex_);
  try {
    serial_.write(frame, size);
  } catch (const std::exception & e) {
    tools::logger()->warn("[Gimbal] Failed to write serial: {}", e.what());
  }
}

void Gimbal::read_thread()
{
  tools::logger()->info(
    "[Gimbal] read_thread started. ({} 种上行帧)", GimbalProtocol::rx_frame_count);

  int error_count = 0;

  static_assert(GimbalProtocol::max_frame_size <= 128, "一帧不该超过 128 字节");
  uint8_t frame[GimbalProtocol::max_frame_size];

  while (!quit_) {
    if (error_count > 10000) {
      error_count = 0;
      tools::logger()->warn("[Gimbal] Too many errors, attempting to reconnect...");
      reconnect();
      continue;
    }

    // ① 先读一个字节，按它在帧表里找是哪一种帧
    uint8_t head0;
    if (!read(&head0, 1)) {
      error_count++;
      continue;
    }

    const auto * spec = find_rx_frame(head0);
    if (spec == nullptr) continue;  // 不在帧表里，丢弃这个字节重新对齐

    frame[0] = head0;

    // ② 校验第二个帧头字节。先校验再往下读，避免帧头不匹配时把后面一帧的开头吃掉
    uint8_t head1;
    if (!read(&head1, 1)) {
      error_count++;
      continue;
    }
    if (head1 != spec->head1) continue;
    frame[1] = head1;

    auto t = std::chrono::steady_clock::now();

    // ③ 读完剩下的部分
    if (!read(frame + 2, spec->size - 2)) {
      error_count++;
      continue;
    }

    if (!GimbalProtocol::rx_check(*spec, frame, crc_order_)) {
      // 用另一种字节序再试一次：命中就说明电控的约定和我们配的不一样。
      // 只打日志提示，绝不采信 —— 免得把真·校验失败也放过去。
      const auto other = crc_order_ == tools::CrcByteOrder::Big ? tools::CrcByteOrder::Little
                                                                : tools::CrcByteOrder::Big;
      if (GimbalProtocol::rx_check(*spec, frame, other) && !crc_hint_printed_.exchange(true)) {
        tools::logger()->warn(
          "[Gimbal] CRC 按 {} 校验失败、按 {} 通过 —— 这块电控的 CRC 字节序很可能是 {}。"
          "请把配置里的 crc_byte_order 改成 \"{}\"（改完不需要重新编译）",
          order_name(crc_order_), order_name(other), order_name(other), order_name(other));
      } else if (!crc_hint_printed_.load()) {
        tools::logger()->debug(
          "[Gimbal] CRC16 check failed (kind {}).", static_cast<int>(spec->kind));
      }
      continue;
    }

    error_count = 0;

    RxOut out;
    GimbalProtocol::rx_decode(*spec, frame, out);

    if (spec->kind == RxKind::Vision) {
      auto & fb = out.vision;

      // 这块电控的实际符号约定 → 内部约定（抬头为正）
      fb.pitch *= pitch_sign_;
      fb.pitch_vel *= pitch_sign_;

      queue_.push({fb.q, t});

      std::lock_guard<std::mutex> lock(mutex_);
      state_.yaw = fb.yaw;
      state_.yaw_vel = fb.yaw_vel;
      state_.pitch = fb.pitch;
      state_.pitch_vel = fb.pitch_vel;
      state_.bullet_speed = fb.bullet_speed;
      state_.bullet_count = fb.bullet_count;
      state_.yaw_offset = fb.yaw_offset;
      state_.pitch_offset = fb.pitch_offset;
      state_.state = fb.state;
      state_.p1_angle = fb.p1_angle;
      state_.p2_angle = fb.p2_angle;
      state_.posture = fb.posture;
      mode_ = fb.mode;
      if (!fb.mode_valid) {
        tools::logger()->warn("[Gimbal] Invalid mode: {}", fb.raw_mode);
      }
    } else if (spec->kind == RxKind::Nav) {
      std::lock_guard<std::mutex> lock(mutex_);
      nav_state_ = out.nav;
    } else {  // RxKind::Game（帧 E 赛制专属）
      std::lock_guard<std::mutex> lock(mutex_);
      game_state_ = out.game;
    }
  }

  tools::logger()->info("[Gimbal] read_thread stopped.");
}

void Gimbal::reconnect()
{
  int max_retry_count = 10;
  for (int i = 0; i < max_retry_count && !quit_; ++i) {
    tools::logger()->warn("[Gimbal] Reconnecting serial, attempt {}/{}...", i + 1, max_retry_count);
    try {
      serial_.close();
      std::this_thread::sleep_for(std::chrono::seconds(1));
    } catch (...) {
    }

    try {
      serial_.open();  // 尝试重新打开
      queue_.clear();
      tools::logger()->info("[Gimbal] Reconnected serial successfully.");
      break;
    } catch (const std::exception & e) {
      tools::logger()->warn("[Gimbal] Reconnect failed: {}", e.what());
      std::this_thread::sleep_for(std::chrono::seconds(1));
    }
  }
}

}  // namespace io
