#include <fmt/core.h>

#include <atomic>
#include <chrono>
#include <optional>
#include <string>
#include <thread>

#include <opencv2/opencv.hpp>

#include "io/camera.hpp"
#include "io/gimbal/gimbal.hpp"
#include "io/ros2/ros2.hpp"
#include "io/usbcamera/usbcamera.hpp"
#include "tasks/auto_aim/planner/planner.hpp"
#include "tasks/auto_aim/solver.hpp"
#include "tasks/auto_aim/tracker.hpp"
#include "tasks/auto_aim/yolo.hpp"
#include "tasks/omniperception/decider.hpp"
#include "tasks/omniperception/perceptron.hpp"
#include "tools/exiter.hpp"
#include "tools/logger.hpp"
#include "tools/math_tools.hpp"
#include "tools/recorder.hpp"
#include "tools/yaml.hpp"
#include "tools/thread_safe_queue.hpp"

// ============================================================================
// 27 赛季哨兵主程序
//
// 结构（三条线程 + 两条由库自己管的后台线程）：
//
//   主线程（相机帧率）        主海康 → yolo → tracker → target_queue
//   Perceptron（库内线程）    左/右 USB → yolo → detection_queue
//   控制线程（100Hz）         规划出云台指令 → gimbal.send
//   导航线程（50Hz）          ROS2 cmd_vel/姿态 ⇄ 串口 nav 帧
//   Gimbal（库内线程）        串口收发（视觉帧 + nav 帧）
//
// 几条原则：
//   - io::Gimbal 只是传输层，任何"决策"（扫描、选靶）都不往它里面塞
//   - 下发的是 plan.v_yaw / plan.v_pitch（plan.yaw / plan.pitch 是纯净目标轨迹，
//     只用于观察）。哨兵 v1.2 已去掉稳态补偿偏置，gs.yaw_offset / pitch_offset 恒 0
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
}  // namespace

const std::string keys =
  "{help h usage ? |                       | 输出命令行参数说明}"
  "{rec            | false                 | 是否录制图像与四元数}"
  "{@config-path   | configs/sentry.yaml   | 位置参数，yaml配置文件路径 }";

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

  tools::Exiter exiter;
  auto yaml = tools::load(config_path);
  auto recorder_min_free_memory_ratio =
    tools::read<double>(yaml, "recorder_min_free_memory_ratio", 0.0);

  tools::Recorder recorder(30, recorder_min_free_memory_ratio);

  // ---- 通信：串口（视觉帧 + nav 帧）与 ROS2（与导航之间）----
  io::Gimbal gimbal(config_path);
  io::ROS2 ros2;

  // ---- 相机：主海康用于自瞄，左/右 USB 用于侧向寻敌 ----
  io::Camera camera(config_path);
  io::USBCamera left_camera("video0", config_path, "left");
  io::USBCamera right_camera("video2", config_path, "right");

  // ---- 自瞄 ----
  auto_aim::YOLO yolo(config_path, false);
  auto_aim::Solver solver(config_path);
  auto_aim::Tracker tracker(config_path, solver);
  auto_aim::Planner planner(config_path);

  // ---- 侧向感知：左/右 USB 相机由 Perceptron 自己在后台跑 ----
  omniperception::Decider decider(config_path);
  omniperception::Perceptron perceptron(&left_camera, &right_camera, config_path);

  // 主线程 → 控制线程。只保留最新一个目标，控制线程不追历史
  tools::ThreadSafeQueue<std::optional<auto_aim::Target>, true> target_queue(1);
  target_queue.push(std::nullopt);

  std::atomic<bool> quit{false};
  // 穿越姿态指令（traverse_stance_cmd → 帧 A mode STANCE 位），默认普通姿态
  std::atomic<uint8_t> stance_cmd{1};

  // 侧向转向相关（可在 yaml 覆盖）：
  //   side_turn_timeout  转向超时：主相机一直没发现目标则停下、回自主扫描
  //   side_turn_cooldown 停转后这段时间内忽略侧向结果，避免原地反复起转
  const double side_turn_timeout = tools::read<double>(yaml, "side_turn_timeout", 1.5);
  const double side_turn_cooldown = tools::read<double>(yaml, "side_turn_cooldown", 0.5);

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

    // 侧向转向状态：转向期间朝该侧相机方向转；主相机发现目标立即锁定，
    // 超时仍未发现目标则停转并回自主扫描
    bool side_turning = false;
    bool side_turn_from_lost = false;  // 起转时主相机是否没有目标
    uint8_t side_source = io::SIDE_NONE;
    double side_target_yaw = 0.0;
    double side_target_pitch = 0.0;
    auto_aim::ArmorPriority side_target_priority = auto_aim::ArmorPriority::fifth;
    std::chrono::steady_clock::time_point side_turn_start =
      std::chrono::steady_clock::now();
    std::chrono::steady_clock::time_point side_suppress_until =
      std::chrono::steady_clock::now();

    while (!quit) {
      auto now = std::chrono::steady_clock::now();

      auto gs = gimbal.state();
      auto target = target_queue.front();

      // 每个周期都抽空侧向队列，避免主相机有目标时旧结果堆积
      auto side = decider.select(perceptron.get_detection_queue());

      auto start_side_turn = [&](const omniperception::SideObservation & obs, bool from_lost) {
        side_turning = true;
        side_turn_from_lost = from_lost;
        side_source = obs.camera == "right" ? io::SIDE_RIGHT : io::SIDE_LEFT;
        side_target_priority = obs.priority;
        side_target_yaw = tools::limit_rad(gs.yaw + obs.delta_yaw);
        side_target_pitch = tools::limit_rad(gs.pitch + obs.delta_pitch);
        side_turn_start = now;
        scanning = false;
        lost_frames = 0;
      };

      // 1) 侧向转向进行中：决定继续转、锁定或超时回扫
      bool just_locked = false;
      if (side_turning) {
        bool lock_to_aim = false;
        if (target.has_value() &&
            (side_turn_from_lost || target->priority <= side_target_priority)) {
          // 主相机发现了目标（或主相机目标已不差于侧向目标）：直接锁定
          side_turning = false;
          side_source = io::SIDE_NONE;
          lock_to_aim = true;
          just_locked = true;
        }

        if (!lock_to_aim &&
            std::chrono::duration<double>(now - side_turn_start).count() >= side_turn_timeout) {
          // 转动一定时间仍没锁定：停止并回自主扫描
          side_turning = false;
          side_source = io::SIDE_NONE;
          side_suppress_until =
            now + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                    std::chrono::duration<double>(side_turn_cooldown));
          scanning = true;
          scan_yaw = gs.yaw;
          lost_frames = kLostFramesBeforeScan;
        }

        if (side_turning) {
          // 有新侧向观测就刷新朝向，否则保持上次目标角继续转
          if (side.has_value()) {
            side_source = side->camera == "right" ? io::SIDE_RIGHT : io::SIDE_LEFT;
            side_target_priority = side->priority;
            side_target_yaw = tools::limit_rad(gs.yaw + side->delta_yaw);
            side_target_pitch = tools::limit_rad(gs.pitch + side->delta_pitch);
          }
          gimbal.send(
            true, false, side_target_yaw, 0, 0, side_target_pitch, 0, 0, stance_cmd.load(),
            side_source);
          std::this_thread::sleep_for(kPlanPeriod);
          continue;
        }
      }

      // 2) 主相机有目标：侧向有更高优先级则转向侧向相机，否则正常自瞄
      if (target.has_value()) {
        const bool side_wins = !just_locked && now >= side_suppress_until && side.has_value() &&
                               side->priority < target->priority;
        if (side_wins) {
          start_side_turn(*side, false);
          gimbal.send(
            true, false, side_target_yaw, 0, 0, side_target_pitch, 0, 0, stance_cmd.load(),
            side_source);
        } else {
          scanning = false;
          lost_frames = 0;

          auto plan = planner.plan(
            target, gs.bullet_speed, gs.yaw, gs.pitch, gs.yaw_offset, gs.pitch_offset);

          gimbal.send(
            plan.control, plan.fire, plan.v_yaw, plan.yaw_vel, plan.yaw_acc, plan.v_pitch,
            plan.pitch_vel, plan.pitch_acc, stance_cmd.load(), io::SIDE_NONE);
        }
      } else {
        // 3) 主相机没目标
        const bool side_visible = side.has_value() && now >= side_suppress_until;
        if (side_visible) {
          // 侧向看到目标：转向该侧向相机
          start_side_turn(*side, true);
          gimbal.send(
            true, false, side_target_yaw, 0, 0, side_target_pitch, 0, 0, stance_cmd.load(),
            side_source);
        } else if (lost_frames < kLostFramesBeforeScan) {
          // 刚丢目标：锁存当前角度原地保持，别急着扫。
          // 不能每周期回读 gs.yaw/gs.pitch 当目标：那是"测量值→目标"的闭环，
          // 只要电控侧有零点/比例偏差，每个周期都会累加一点，表现为缓慢漂移
          if (lost_frames == 0) {
            hold_yaw = gs.yaw;
            hold_pitch = gs.pitch;
          }
          ++lost_frames;
          gimbal.send(
            true, false, hold_yaw, 0, 0, hold_pitch, 0, 0, stance_cmd.load(), io::SIDE_NONE);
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
      }

      std::this_thread::sleep_for(kPlanPeriod);
    }
  });

  // ---------------- 导航转发线程（50Hz）----------------
  auto nav_thread = std::thread([&] {
    io::NavCommand last_nav;  // 最近一条非零指令
    auto last_rx = std::chrono::steady_clock::now() - 1s;  // 一开始就当作已超时

    // 穿越相关：最近一次收到的 ROS 指令（诊断日志用）与发给电控的大 Yaw。
    // 导航无有效 TF 时不会发布指令，这里保留上一次的值，不用 0 冒充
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
        stance_status = 2;  // 过洞就绪（真实下趴稳定后电控才置位）
      } else if ((gs.state & io::VF_STATE_AIM_RDY) && !(gs.state & io::VF_STATE_MOVING)) {
        stance_status = 1;  // 普通直立就绪（瞄准就绪且不在过渡中）
      }
      ros2.publish_traverse_stance_status(stance_status);

      // 过隧通信诊断（1 Hz）：区分「ROS 没收到」「映射漏判」「电控没切」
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
    // 相机掉线时 read 会持续阻塞，收到退出请求后返回 false，立即结束主循环
    if (!camera.read(img, t)) break;
    auto q = gimbal.q(t);
    if (record) recorder.record(img, q, t);

    solver.set_R_gimbal2world(q);

    auto armors = yolo.detect(img);
    decider.filter_and_prioritize(armors);
    auto targets = tracker.track(armors, t);

    if (!targets.empty())
      target_queue.push(targets.front());
    else
      target_queue.push(std::nullopt);

    if (cv::waitKey(1) == 'q') break;
  }

  quit = true;
  if (plan_thread.joinable()) plan_thread.join();
  if (nav_thread.joinable()) nav_thread.join();

  gimbal.send(false, false, 0, 0, 0, 0, 0, 0);
  tools::logger()->info("[sentry] 已退出");

  return 0;
}
