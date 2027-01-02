#include <fmt/core.h>

#include <atomic>
#include <chrono>
#include <cstdlib>
#include <optional>
#include <thread>

#include <opencv2/opencv.hpp>

#include "io/camera.hpp"
#include "io/gimbal/gimbal.hpp"
#include "io/ros2/ros2.hpp"
#include "tasks/auto_aim/planner/planner.hpp"
#include "tasks/auto_aim/solver.hpp"
#include "tasks/auto_aim/tracker.hpp"
#include "tasks/auto_aim/yolo.hpp"
#include "tools/exiter.hpp"
#include "tools/img_tools.hpp"
#include "tools/logger.hpp"
#include "tools/math_tools.hpp"
#include "tools/recorder.hpp"
#include "tools/yaml.hpp"
#include "tools/thread_safe_queue.hpp"

#ifdef USE_RERUN
#include <rerun.hpp>
#endif

// ============================================================================
// 27 赛季哨兵主程序（无侧向感知版）
//
// 与 src/sentry.cpp 的区别：不接左/右 USB 相机，没有 Perceptron / Decider。
// 主相机丢了目标之后没有"侧向看到就转过去"这一步，直接原地保持 → 匀速扫描。
//
// 结构（两条线程 + 两条由库自己管的后台线程）：
//
//   主线程（相机帧率）        主海康 → yolo → tracker → target_queue
//   控制线程（100Hz）         规划出云台指令 → gimbal.send
//   导航线程（50Hz）          ROS2 cmd_vel/姿态 ⇄ 串口 nav 帧
//   Gimbal（库内线程）        串口收发（视觉帧 + nav 帧）
//
// 几条原则（与 sentry.cpp 一致）：
//   - io::Gimbal 只是传输层，任何"决策"（扫描、选靶）都不往它里面塞
//   - 下发的是 plan.v_yaw / plan.v_pitch，它们已叠加稳态补偿偏置
//     （plan.yaw / plan.pitch 是纯净目标轨迹，只用于观察）
//   - 全程按内部约定写：pitch 抬头为正，yaw 向左为正。
//     若上机发现 pitch 反向，在 configs/sentry.yaml 里加 pitch_sign: -1，
//     不要改这里的代码
// ============================================================================

using namespace std::chrono_literals;

namespace
{
// 控制线程周期 → 100Hz。云台底层需要比相机帧率更高的指令刷新率
constexpr auto kPlanPeriod = 10ms;

// 导航转发周期 → 50Hz。频率太低会让 nav→电控 的转发出现台阶（跳变）
constexpr auto kNavPeriod = 20ms;

// 导航超过这么久没给新指令就发零停车，避免断连后底盘继续按老指令跑
constexpr double kNavTimeoutSec = 0.3;

// 扫描：由电控自己扫（帧 A 的 SCAN 位），视觉只负责开关，速度不在视觉侧定义

// 丢掉目标后先保持不动这么多帧，给 tracker 一点恢复时间再切扫描
constexpr int kLostFramesBeforeScan = 25;

void draw_armors(cv::Mat & img, const std::list<auto_aim::Armor> & armors)
{
  for (const auto & armor : armors) {
    cv::rectangle(img, armor.box, {0, 255, 0}, 1);
    tools::draw_points(img, armor.points, {0, 255, 0});
    tools::draw_text(
      img, fmt::format("{:.2f}", armor.confidence), armor.box.tl(), {0, 255, 0}, 0.6, 1);
  }
}

}  // namespace

const std::string keys =
  "{help h usage ? |                       | 输出命令行参数说明}"
  "{rec            | false                 | 是否录制图像与四元数}"
  "{d display      |                       | 显示主相机画面（检测框 + 重投影）}"
  "{rerun          |                       | 推送主相机画面到 rerun viewer（需 BUILD_DEBUG=ON 编译）}"
  "{ip             | 127.0.0.1             | rerun viewer 的 IP 地址 }"
  "{@config-path   | configs/sentry.yaml | 位置参数，yaml配置文件路径 }";

int main(int argc, char * argv[])
{
  cv::CommandLineParser cli(argc, argv, keys);
  if (cli.has("help")) {
    cli.printMessage();
    return 0;
  }
  auto config_path = cli.get<std::string>(0);
  if (config_path.empty()) {
    cli.printMessage();
    return 0;
  }
  auto record = cli.get<bool>("rec");
  auto display = cli.has("display");
  auto use_rerun = cli.has("rerun");
  auto rerun_ip = cli.get<std::string>("ip");

  // SSH/无头环境下 imshow 会因 GTK 初始化失败直接 abort，自动关掉
  const bool has_display_env =
    std::getenv("DISPLAY") != nullptr || std::getenv("WAYLAND_DISPLAY") != nullptr;
  if (display && !has_display_env) {
    tools::logger()->warn("no DISPLAY/WAYLAND_DISPLAY, --display disabled");
    display = false;
  }

  tools::Exiter exiter;
  auto yaml = tools::load(config_path);
  auto recorder_min_free_memory_ratio =
    tools::read<double>(yaml, "recorder_min_free_memory_ratio", 0.0);

  tools::Recorder recorder(30, recorder_min_free_memory_ratio);

#ifdef USE_RERUN
  std::optional<rerun::RecordingStream> rec_stream;
  if (use_rerun) {
    rec_stream.emplace("gxu_sentry_no_omni");
    rec_stream->connect_grpc("rerun+http://" + rerun_ip + ":9876/proxy").exit_on_failure();
    tools::logger()->info("rerun connected: {}:9876", rerun_ip);
  }
#else
  if (use_rerun) {
    tools::logger()->warn("未启用 BUILD_DEBUG 编译，--rerun 无效");
    use_rerun = false;
  }
#endif

  // ---- 通信：串口（视觉帧 + nav 帧）与 ROS2（与导航之间）----
  io::Gimbal gimbal(config_path);
  io::ROS2 ros2;

  // ---- 相机：只有主海康 ----
  io::Camera camera(config_path);

  // ---- 自瞄 ----
  auto_aim::YOLO yolo(config_path, false);
  auto_aim::Solver solver(config_path);
  auto_aim::Tracker tracker(config_path, solver);
  auto_aim::Planner planner(config_path);

  // 主线程 → 控制线程。只保留最新一个目标，控制线程不追历史
  tools::ThreadSafeQueue<std::optional<auto_aim::Target>, true> target_queue(1);
  target_queue.push(std::nullopt);

  std::atomic<bool> quit{false};
  // 穿越姿态指令（traverse_stance_cmd → 帧 A mode STANCE 位），默认普通姿态
  std::atomic<uint8_t> stance_cmd{1};

  // ---------------- 控制线程（100Hz）----------------
  auto plan_thread = std::thread([&] {
    bool scanning = false;
    int lost_frames = 0;

    // 扫描：开关交给电控，这里只锁存进入扫描时的角度，供扫描期间占位
    double scan_yaw = 0;      // 扫描期间下发的 yaw（进入扫描时锁存）
    double scan_pitch = 0;    // 扫描期间下发的 pitch（进入扫描时锁存）

    // 刚丢目标的原地保持：进入保持时锁存一次，之后不再回读测量值
    double hold_yaw = 0;
    double hold_pitch = 0;

    while (!quit) {
      auto now = std::chrono::steady_clock::now();

      auto gs = gimbal.state();
      auto target = target_queue.front();

      if (target.has_value()) {
        // 正常自瞄
        scanning = false;
        lost_frames = 0;

        auto plan = planner.plan(
          target, gs.bullet_speed, gs.yaw, gs.pitch, gs.yaw_offset, gs.pitch_offset);

        gimbal.send(
          plan.control, plan.fire, plan.v_yaw, plan.yaw_vel, plan.yaw_acc, plan.v_pitch,
          plan.pitch_vel, plan.pitch_acc, stance_cmd.load());

      } else if (lost_frames < kLostFramesBeforeScan) {
        // 刚丢目标：锁存当前角度原地保持，别急着扫。
        // 不能每周期回读 gs.yaw/gs.pitch 当目标：那是"测量值→目标"的闭环，
        // 只要电控侧有零点/比例偏差，每个周期都会累加一点，表现为缓慢漂移
        if (lost_frames == 0) {
          hold_yaw = gs.yaw;
          hold_pitch = gs.pitch;
        }
        ++lost_frames;
        gimbal.send(true, false, hold_yaw, 0, 0, hold_pitch, 0, 0, stance_cmd.load());

      } else {
        // 扫掠：只给电控一个"开始扫描"的开关，扫描角速度与方向由电控自己决定。
        // 期间下发的 yaw/pitch 只是进入扫描时的锁存值（电控扫描时不看这两个角度），
        // 不回读测量值，避免"测量值当目标"的闭环漂移
        if (!scanning) {
          scanning = true;
          scan_yaw = gs.yaw;
          scan_pitch = gs.pitch;
        }
        gimbal.send(
          true, false, scan_yaw, 0, 0, scan_pitch, 0, 0, stance_cmd.load(), io::SIDE_NONE, true);
      }

      std::this_thread::sleep_for(kPlanPeriod);
    }
  });

  // ---------------- 导航转发线程（50Hz）----------------
  auto nav_thread = std::thread([&] {
    io::NavCommand last_nav;  // 最近一条非零指令
    auto last_rx = std::chrono::steady_clock::now() - 1s;  // 一开始就当作已超时

    // 最近一次收到的穿越指令与发给电控的大 Yaw（导航断流时保留上次值，不用 0 冒充）
    uint8_t rx_stance_cmd = 1;
    float rx_actual_yaw = 0;
    float actual_yaw = 0;
    auto last_stance_rx = std::chrono::steady_clock::now() - 1s;
    auto last_log = std::chrono::steady_clock::now() - 1s;

    while (!quit) {
      auto now = std::chrono::steady_clock::now();

      // 导航 → 电控（底盘速度）
      io::NavCommand nav;
      if (auto cmd = ros2.cmd_vel()) {
        nav.vx = cmd->linear.x;
        nav.vy = cmd->linear.y;
        last_nav = nav;
        last_rx = now;
      } else if (std::chrono::duration<double>(now - last_rx).count() < kNavTimeoutSec) {
        // 导航的发布频率和这里的采样频率不一致，超时前沿用上一条，避免一顿一顿
        nav = last_nav;
      }
      // 超时则保持全零 = 停车

      // 决策指令（sentry_cmd → 帧 B）
      auto sentry_cmd = ros2.sentry_cmd();
      nav.cmd_posture = sentry_cmd.cmd_posture;
      nav.cmd_enhance_stance = sentry_cmd.cmd_enhance_stance;
      nav.cmd_allow_ammo_target = sentry_cmd.cmd_allow_ammo_target;
      nav.cmd_trigger_remote_ammo = sentry_cmd.cmd_trigger_remote_ammo;
      nav.cmd_trigger_remote_hp = sentry_cmd.cmd_trigger_remote_hp;

      // 穿越姿态指令（traverse_stance_cmd → 帧 A mode STANCE 位 + 帧 B actual_yaw）
      if (auto sc = ros2.traverse_stance_cmd()) {
        stance_cmd.store(sc->stance_cmd);
        rx_stance_cmd = sc->stance_cmd;
        rx_actual_yaw = sc->actual_yaw;
        actual_yaw = sc->actual_yaw;
        last_stance_rx = now;
      }
      nav.actual_yaw = actual_yaw;

      gimbal.send_nav(nav);

      // 电控 → 导航（裁判/决策 + 赛制数据）
      ros2.publish_referee(gimbal.nav_state(), gimbal.game_state());

      // 穿越姿态到位状态（帧 C state 位图 → traverse_stance_status）
      auto gs = gimbal.state();
      uint8_t stance_status = 0;
      if (gs.state & io::VF_STATE_FAULT) {
        stance_status = 0;  // 故障：不算到位
      } else if (gs.state & io::VF_STATE_TUNNEL_RDY) {
        stance_status = 2;  // 过洞就绪
      } else if ((gs.state & io::VF_STATE_AIM_RDY) && !(gs.state & io::VF_STATE_MOVING)) {
        stance_status = 1;  // 普通直立就绪
      }
      ros2.publish_traverse_stance_status(stance_status);

      // 过隧通信诊断（1 Hz）
      if (now - last_log >= 1s) {
        last_log = now;
        tools::logger()->info(
          "[traverse] rx stance_cmd={} actual_yaw={:.3f} ({} ms ago) | tx_stance={} | "
          "gs.state=0x{:02X} p1={:.3f} p2={:.3f} | stance_status={}",
          rx_stance_cmd, rx_actual_yaw,
          std::chrono::duration_cast<std::chrono::milliseconds>(now - last_stance_rx).count(),
          stance_cmd.load(), gs.state, gs.p1_angle, gs.p2_angle, stance_status);
      }

      std::this_thread::sleep_for(kNavPeriod);
    }
  });

  // ---------------- 主线程：感知 ----------------
  cv::Mat img;
  std::chrono::steady_clock::time_point t;

  while (!exiter.exit()) {
    camera.read(img, t);
    auto q = gimbal.q(t);
    if (record) recorder.record(img, q, t);

    solver.set_R_gimbal2world(q);

    auto armors = yolo.detect(img);
    auto targets = tracker.track(armors, t);

    if (!targets.empty())
      target_queue.push(targets.front());
    else
      target_queue.push(std::nullopt);

    if (display || use_rerun) {
      cv::Mat view = img.clone();
      draw_armors(view, armors);
      // tracker 解算出的目标装甲板位置重投影（黄色），用于验证 solver 是否正确
      for (const auto & target : targets) {
        for (const auto & xyza : target.armor_xyza_list()) {
          auto pts =
            solver.reproject_armor(xyza.head(3), xyza[3], target.armor_type, target.name);
          tools::draw_points(view, pts, {255, 255, 0});
        }
      }
      tools::draw_text(view, tracker.state(), {10, 30}, {255, 255, 255}, 0.8, 1);

      if (display) {
        cv::imshow("sentry_no_omni", view);
        if (cv::waitKey(1) == 'q') break;
      }
#ifdef USE_RERUN
      if (use_rerun) {
        cv::Mat half;
        cv::resize(view, half, {}, 0.5, 0.5);
        std::vector<uchar> encoded;
        cv::imencode(".jpg", half, encoded);
        rec_stream->log("camera/main", rerun::EncodedImage::from_bytes(encoded));
      }
#endif
    } else if (cv::waitKey(1) == 'q')
      break;
  }

  quit = true;
  if (plan_thread.joinable()) plan_thread.join();
  if (nav_thread.joinable()) nav_thread.join();

  gimbal.send(false, false, 0, 0, 0, 0, 0, 0);
  tools::logger()->info("[sentry_no_omni] 已退出");

  return 0;
}
