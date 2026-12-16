#include <fmt/core.h>

#include <array>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <deque>
#include <mutex>
#include <optional>
#include <thread>

#include <opencv2/opencv.hpp>
#include <rerun.hpp>

#include "io/camera.hpp"
#include "io/gimbal/gimbal.hpp"
#include "io/ros2/ros2.hpp"
#include "tasks/auto_aim/planner/planner.hpp"
#include "tasks/auto_aim/solver.hpp"
#include "tasks/auto_aim/tracker.hpp"
#include "tasks/auto_aim/yolo.hpp"
#include "tools/exiter.hpp"
#include "tools/img_tools.hpp"
#include "tools/math_tools.hpp"
#include "tools/thread_safe_queue.hpp"
#include "tools/yaml.hpp"

// ============================================================================
// 27 赛季哨兵自瞄调试程序（MPC + Rerun 可视化 + 哨兵通信/ROS2）
//
// 与 auto_aim_debug_mpc 结构一致：控制线程跑 MPC 并把 yaw/pitch/开火/云台坐标系/
// 目标装甲板画到 Rerun；额外补上哨兵的两条通信链路：
//   - 导航线程（10Hz）：ROS2 cmd_vel/sentry_cmd → 帧 B → 串口，串口帧 D/F → ROS2
//   - 主线程：相机 + 四元数 → solver
//
// 用法：
//   ./sentry_debug_mpc --rerun=true --ip=192.168.1.18 --f=true --imshow=true configs/sentry.yaml
// ============================================================================

using namespace std::chrono_literals;

namespace
{
constexpr auto kNavPeriod = 100ms;
constexpr double kNavTimeoutSec = 0.3;
}  // namespace

const std::string keys =
  "{help h usage ? |                        | 输出命令行参数说明}"
  "{ip             | 192.168.1.18           | Rerun 查看器的IP地址}"
  "{f              | true                   | 是否开火}"
  "{imshow         | true                   | 是否显示图像窗口}"
  "{rerun          | false                  | 是否将数据记录到Rerun}"
  "{nav            | true                   | 是否启用导航通信（ROS2 + 导航线程）}"
  "{@config-path   | configs/sentry.yaml    | 位置参数，yaml配置文件路径 }";

int main(int argc, char * argv[])
{
  tools::Exiter exiter;

  cv::CommandLineParser cli(argc, argv, keys);
  auto config_path = cli.get<std::string>(0);
  auto rerun_ip = cli.get<std::string>("ip");
  auto fire = cli.get<bool>("f");
  auto imshow = cli.get<bool>("imshow");
  auto rerun = cli.get<bool>("rerun");
  auto nav = cli.get<bool>("nav");

  if (cli.has("help") || config_path.empty()) {
    cli.printMessage();
    return 0;
  }

  std::optional<rerun::RecordingStream> rec;
  if (rerun) {
    rec.emplace("gxu_sentry_debug_mpc");
    rec->connect_grpc("rerun+http://" + rerun_ip + ":9876/proxy").exit_on_failure();
  }

  io::Gimbal gimbal(config_path);
  std::optional<io::ROS2> ros2;
  if (nav) ros2.emplace();
  io::Camera camera(config_path);

  auto_aim::YOLO yolo(config_path, imshow);
  auto_aim::Solver solver(config_path);
  auto_aim::Tracker tracker(config_path, solver);
  auto_aim::Planner planner(config_path);

  auto yaml = tools::load(config_path);
  auto R_gimbal2imubody_data = tools::read<std::vector<double>>(yaml, "R_gimbal2imubody");
  Eigen::Matrix<double, 3, 3, Eigen::RowMajor> R_gimbal2imubody(R_gimbal2imubody_data.data());
  auto fire_duty_window = tools::read<size_t>(yaml, "fire_duty_window", 500);

  tools::ThreadSafeQueue<std::optional<auto_aim::Target>, true> target_queue(1);
  target_queue.push(std::nullopt);

  std::mutex shared_q_mutex;
  Eigen::Quaterniond shared_q = Eigen::Quaterniond::Identity();
  bool shared_q_ready = false;

  std::atomic<bool> quit = false;
  // 穿越姿态指令（traverse_stance_cmd → 帧 A mode STANCE 位），默认普通姿态
  std::atomic<uint8_t> stance_cmd{1};

  // ---------------- 控制线程（200Hz）：MPC + Rerun 可视化 ----------------
  auto plan_thread = std::thread([&]() {
    std::deque<bool> fire_history;
    const size_t history_max_size = fire_duty_window;
    size_t rerun_counter = 0;
    const size_t rerun_interval = 4;  // 200Hz -> 50Hz

    while (!quit) {
      auto target = target_queue.front();
      auto gs = gimbal.state();
      auto plan =
        planner.plan(target, gs.bullet_speed, gs.yaw, gs.pitch, gs.yaw_offset, gs.pitch_offset);

      // 哨兵约定：pitch 抬头为正，符号由 configs/sentry.yaml 的 pitch_sign 统一处理
      gimbal.send(
        plan.control, plan.fire && fire, plan.v_yaw, plan.yaw_vel, plan.yaw_acc, plan.v_pitch,
        plan.pitch_vel, plan.pitch_acc, stance_cmd.load());

      bool do_rerun = rerun && (rerun_counter % rerun_interval == 0);

      Eigen::Quaterniond q_gimbal;
      {
        std::lock_guard<std::mutex> lock(shared_q_mutex);
        q_gimbal = shared_q_ready ? shared_q : Eigen::Quaterniond::Identity();
      }
      Eigen::Matrix3d R_imubody2world = q_gimbal.toRotationMatrix();
      Eigen::Matrix3d R_gimbal2world = R_imubody2world * R_gimbal2imubody;

      // 云台坐标系（红绿蓝 XYZ 三轴）
      if (do_rerun) {
        rec->log(
          "world/gimbal",
          rerun::Transform3D(
            rerun::components::Translation3D(0.0f, 0.0f, 0.0f),
            rerun::components::TransformMat3x3(std::array<float, 9>{
              (float)R_gimbal2world(0, 0), (float)R_gimbal2world(1, 0), (float)R_gimbal2world(2, 0),
              (float)R_gimbal2world(0, 1), (float)R_gimbal2world(1, 1), (float)R_gimbal2world(2, 1),
              (float)R_gimbal2world(0, 2), (float)R_gimbal2world(1, 2), (float)R_gimbal2world(2, 2)})),
          rerun::TransformAxes3D(0.5));
      }

      // 云台前方水平指向线
      Eigen::Vector3d forward_world = R_gimbal2world.col(0);
      forward_world.z() = 0.0;
      if (forward_world.norm() > 1e-6) forward_world.normalize();
      else forward_world = Eigen::Vector3d(1.0, 0.0, 0.0);
      Eigen::Vector3d local_dir = R_gimbal2world.transpose() * forward_world;
      Eigen::Vector3d local_offset = R_gimbal2world.transpose() * Eigen::Vector3d(0, 0, 0);

      std::vector<rerun::components::LineStrip3D> strips;
      strips.push_back(rerun::components::LineStrip3D({
        {(float)local_offset.x(), (float)local_offset.y(), (float)local_offset.z()},
        {(float)(local_offset.x() + 8.0 * local_dir.x()),
         (float)(local_offset.y() + 8.0 * local_dir.y()),
         (float)(local_offset.z() + 8.0 * local_dir.z())}}));

      fire_history.push_back(plan.fire);
      if (fire_history.size() > history_max_size) fire_history.pop_front();
      double fire_duty = 0.0;
      for (bool f : fire_history) {
        if (f) fire_duty += 1.0;
      }
      fire_duty /= fire_history.size();
      auto ypr = tools::eulers(q_gimbal, 2, 1, 0);

      if (do_rerun) {
        rec->log("world/gimbal/yaw_line", rerun::LineStrips3D(strips).with_colors({{255, 165, 0}}));

        rec->log("yaw/plan_yaw", rerun::Scalars(plan.yaw));
        rec->log("yaw/plan_yaw_offset", rerun::Scalars(plan.v_yaw));
        rec->log("yaw/target_yaw", rerun::Scalars(plan.target_yaw));
        rec->log("yaw/gimbal_yaw", rerun::Scalars(ypr[0]));
        rec->log("yaw/gimbal_yaw_vel", rerun::Scalars(gs.yaw_vel));
        rec->log("yaw/plan_yaw_vel", rerun::Scalars(plan.yaw_vel));
        rec->log("yaw/plan_yaw_acc", rerun::Scalars(plan.yaw_acc));

        rec->log("pitch/plan_pitch", rerun::Scalars(plan.pitch));
        rec->log("pitch/plan_pitch_offset", rerun::Scalars(plan.v_pitch));
        rec->log("pitch/target_pitch", rerun::Scalars(plan.target_pitch));
        rec->log("pitch/gimbal_pitch", rerun::Scalars(-ypr[1]));
        rec->log("pitch/plan_pitch_vel", rerun::Scalars(plan.pitch_vel));
        rec->log("pitch/plan_pitch_acc", rerun::Scalars(plan.pitch_acc));

        rec->log("fire/plan_fire", rerun::Scalars(plan.fire ? 1.0f : 0.0f));
        rec->log("fire/fire_enabled", rerun::Scalars(fire ? 1.0f : 0.0f));
        rec->log("fire/bullet_speed", rerun::Scalars(gs.bullet_speed));
        rec->log("fire/duty_cycle", rerun::Scalars(fire_duty));
      }

      // 目标装甲板 + 预测击打点
      if (target.has_value()) {
        auto armor_xyza_list = target->armor_xyza_list();

        float armor_width = (target->armor_type == auto_aim::ArmorType::big) ? 0.230f : 0.135f;
        float armor_height = 0.056f;
        float pitch =
          (target->name == auto_aim::ArmorName::outpost) ? -15.0f * CV_PI / 180.0f : 15.0f * CV_PI / 180.0f;
        float sin_pitch = std::sin(pitch);
        float cos_pitch = std::cos(pitch);

        std::vector<Eigen::Vector3f> base_points = {
          {0.0f, armor_width / 2.0f, armor_height / 2.0f},
          {0.0f, -armor_width / 2.0f, armor_height / 2.0f},
          {0.0f, -armor_width / 2.0f, -armor_height / 2.0f},
          {0.0f, armor_width / 2.0f, -armor_height / 2.0f}};

        std::vector<rerun::Position3D> armor_vertices;
        std::vector<rerun::components::Color> armor_colors;
        for (const auto & xyza : armor_xyza_list) {
          float sin_yaw = std::sin(xyza[3]);
          float cos_yaw = std::cos(xyza[3]);
          Eigen::Matrix3f R_armor2world;
          R_armor2world << cos_yaw * cos_pitch, -sin_yaw, cos_yaw * sin_pitch,
            sin_yaw * cos_pitch, cos_yaw, sin_yaw * sin_pitch, -sin_pitch, 0.0f, cos_pitch;

          Eigen::Vector3f center((float)xyza[0], (float)xyza[1], (float)xyza[2]);
          std::vector<Eigen::Vector3f> p_world(4);
          for (int i = 0; i < 4; i++) p_world[i] = R_armor2world * base_points[i] + center;

          auto add_vertex = [&](int i) {
            armor_vertices.push_back({p_world[i].x(), p_world[i].y(), p_world[i].z()});
            armor_colors.push_back({0, 255, 0, 150});
          };
          add_vertex(0);
          add_vertex(1);
          add_vertex(2);
          add_vertex(0);
          add_vertex(2);
          add_vertex(3);
        }

        Eigen::Vector4d aim_xyza = planner.debug_xyza();
        std::vector<rerun::Position3D> aim_vertices;
        std::vector<rerun::components::Color> aim_colors;
        {
          float aim_yaw = aim_xyza[3];
          float aim_sin_yaw = std::sin(aim_yaw);
          float aim_cos_yaw = std::cos(aim_yaw);
          Eigen::Matrix3f aim_R_armor2world;
          aim_R_armor2world << aim_cos_yaw * cos_pitch, -aim_sin_yaw, aim_cos_yaw * sin_pitch,
            aim_sin_yaw * cos_pitch, aim_cos_yaw, aim_sin_yaw * sin_pitch, -sin_pitch, 0.0f,
            cos_pitch;

          Eigen::Vector3f aim_center((float)aim_xyza[0], (float)aim_xyza[1], (float)aim_xyza[2]);
          std::vector<Eigen::Vector3f> aim_p_world(4);
          for (int i = 0; i < 4; i++) aim_p_world[i] = aim_R_armor2world * base_points[i] + aim_center;

          auto add_aim_vertex = [&](int i) {
            aim_vertices.push_back({aim_p_world[i].x(), aim_p_world[i].y(), aim_p_world[i].z()});
            aim_colors.push_back({255, 0, 0, 150});
          };
          add_aim_vertex(0);
          add_aim_vertex(1);
          add_aim_vertex(2);
          add_aim_vertex(0);
          add_aim_vertex(2);
          add_aim_vertex(3);
        }

        std::vector<rerun::Position3D> vehicle_center = {
          {(float)target->ekf_x()[0], (float)target->ekf_x()[2], (float)target->ekf_x()[4]}};
        std::vector<rerun::Vector3D> vehicle_velocity = {
          {(float)target->ekf_x()[1], (float)target->ekf_x()[3], (float)target->ekf_x()[5]}};

        if (do_rerun) {
          rec->log("world/target/armors", rerun::Clear::FLAT);
          rec->log("world/target/armors_direction", rerun::Clear::FLAT);
          rec->log("world/target/aim_point", rerun::Clear::FLAT);
          rec->log("world/target/aim_direction", rerun::Clear::FLAT);
          if (!armor_vertices.empty()) {
            rec->log(
              "world/target/armors_rect",
              rerun::Mesh3D(armor_vertices).with_vertex_colors(armor_colors));
          }
          if (!aim_vertices.empty()) {
            rec->log(
              "world/target/aim_rect", rerun::Mesh3D(aim_vertices).with_vertex_colors(aim_colors));
          }
          rec->log(
            "world/target/vehicle_center",
            rerun::Points3D(vehicle_center).with_radii({0.03f}).with_colors({{0, 255, 255}}));
          rec->log(
            "world/target/vehicle_velocity",
            rerun::Arrows3D::from_vectors(vehicle_velocity).with_origins(vehicle_center).with_colors(
              {{0, 255, 255}}));
        }

        if (do_rerun) rec->log("scalar/target/w", rerun::Scalars(target->ekf_x()[7]));
        if (do_rerun) rec->log("scalar/target/z", rerun::Scalars(target->ekf_x()[4]));
        if (do_rerun) rec->log("scalar/target/vz", rerun::Scalars(target->ekf_x()[5]));
      } else if (do_rerun) {
        rec->log("world/target/armors", rerun::Clear::FLAT);
        rec->log("world/target/armors_direction", rerun::Clear::FLAT);
        rec->log("world/target/armors_rect", rerun::Clear::FLAT);
        rec->log("world/target/aim_point", rerun::Clear::FLAT);
        rec->log("world/target/aim_direction", rerun::Clear::FLAT);
        rec->log("world/target/aim_rect", rerun::Clear::FLAT);
        rec->log("world/target/vehicle_center", rerun::Clear::FLAT);
        rec->log("world/target/vehicle_velocity", rerun::Clear::FLAT);
      }

      rerun_counter++;
      std::this_thread::sleep_for(5ms);
    }
  });

  // ---------------- 导航线程（10Hz）：ROS2 ⇄ 串口（可选，--nav=false 关闭）----------------
  std::thread nav_thread;  // 默认未启动，--nav=false 时保持此状态
  if (nav) {
    nav_thread = std::thread([&] {
      io::NavCommand last_nav;
      auto last_rx = std::chrono::steady_clock::now() - 1s;  // 一开始当作已超时

      while (!quit) {
        auto now = std::chrono::steady_clock::now();

        // 底盘速度
        io::NavCommand nav;
        if (auto cmd = ros2->cmd_vel()) {
          nav.vx = cmd->linear.x;
          nav.vy = cmd->linear.y;
          last_nav = nav;
          last_rx = now;
        } else if (std::chrono::duration<double>(now - last_rx).count() < kNavTimeoutSec) {
          nav = last_nav;
        }

        // 决策指令（sentry_cmd → 帧 B）
        auto sentry_cmd = ros2->sentry_cmd();
        nav.cmd_posture = sentry_cmd.cmd_posture;
        nav.cmd_enhance_stance = sentry_cmd.cmd_enhance_stance;
        nav.cmd_allow_ammo_target = sentry_cmd.cmd_allow_ammo_target;
        nav.cmd_trigger_remote_ammo = sentry_cmd.cmd_trigger_remote_ammo;
        nav.cmd_trigger_remote_hp = sentry_cmd.cmd_trigger_remote_hp;

        // 穿越姿态指令（traverse_stance_cmd → 帧 A mode STANCE 位）
        if (auto sc = ros2->traverse_stance_cmd()) {
          stance_cmd.store(sc->stance_cmd);
        }

        gimbal.send_nav(nav);

        // 电控 → 导航（帧 D 裁判/决策 + 帧 F 赛制数据）
        auto nav_fb = gimbal.nav_state();
        auto game_fb = gimbal.game_state();
        ros2->publish_referee(nav_fb, game_fb);

        // 穿越姿态到位状态（帧 C state → traverse_stance_status）
        {
          auto gs = gimbal.state();
          uint8_t stance_status = 0;
          if (gs.state == 0) stance_status = 1;       // 普通姿态到位（瞄准就绪）
          else if (gs.state == 1) stance_status = 2;  // 穿越姿态到位（过洞就绪）
          ros2->publish_traverse_stance_status(stance_status);
        }

        if (rerun) {
          rec->log("nav/hp", rerun::Scalars((float)nav_fb.current_hp));
          rec->log("nav/heat", rerun::Scalars((float)nav_fb.shooter_17mm_barrel_heat));
          rec->log("nav/ammo", rerun::Scalars((float)nav_fb.projectile_allowance_17mm));
          rec->log("nav/posture", rerun::Scalars((float)nav_fb.current_posture));
          rec->log("nav/is_attacked", rerun::Scalars((float)nav_fb.is_attacked));
          rec->log("nav/outpost_hp", rerun::Scalars((float)game_fb.outpost_hp));
          rec->log("nav/base_hp", rerun::Scalars((float)game_fb.base_hp));
          rec->log("nav/valid", rerun::Scalars((float)nav_fb.valid));
        }

        std::this_thread::sleep_for(kNavPeriod);
      }
    });
  }

  // ---------------- 主线程：感知 ----------------
  cv::Mat img;
  std::chrono::steady_clock::time_point t;
  auto last_t = std::chrono::steady_clock::now();
  auto fps_start = last_t;
  int fps_count = 0;

  while (!exiter.exit()) {
    camera.read(img, t);
    auto now = std::chrono::steady_clock::now();
    double fps = 1.0 / std::chrono::duration<double>(now - last_t).count();
    last_t = now;

    auto q = gimbal.q(t);
    {
      std::lock_guard<std::mutex> lock(shared_q_mutex);
      shared_q = q;
      shared_q_ready = true;
    }

    solver.set_R_gimbal2world(q);
    auto armors = yolo.detect(img);
    auto targets = tracker.track(armors, t);
    if (!targets.empty())
      target_queue.push(targets.front());
    else
      target_queue.push(std::nullopt);

    if (imshow) {
      if (!targets.empty()) {
        auto target = targets.front();
        std::vector<Eigen::Vector4d> armor_xyza_list = target.armor_xyza_list();
        for (const Eigen::Vector4d & xyza : armor_xyza_list) {
          auto image_points =
            solver.reproject_armor(xyza.head(3), xyza[3], target.armor_type, target.name);
          tools::draw_points(img, image_points, {0, 255, 0});
        }

        Eigen::Vector4d aim_xyza = planner.debug_xyza();
        auto image_points =
          solver.reproject_armor(aim_xyza.head(3), aim_xyza[3], target.armor_type, target.name);
        tools::draw_points(img, image_points, {0, 0, 255});
      }

      tools::draw_text(img, fmt::format("FPS: {:.2f}", fps), {10, 30});
      cv::resize(img, img, {}, 0.5, 0.5);
      cv::imshow("reprojection", img);
    }
    if (rerun) rec->log("scalar/fps", rerun::Scalars((float)fps));
    auto key = cv::waitKey(1);

    ++fps_count;
    auto fps_now = std::chrono::steady_clock::now();
    double elapsed = std::chrono::duration<double>(fps_now - fps_start).count();
    if (elapsed >= 1.0) {
      fmt::print("Processing FPS: {:.1f}\n", fps_count / elapsed);
      std::fflush(stdout);
      fps_count = 0;
      fps_start = fps_now;
    }

    if (key == 'q') break;
  }

  quit = true;
  if (plan_thread.joinable()) plan_thread.join();
  if (nav_thread.joinable()) nav_thread.join();
  gimbal.send(false, false, 0, 0, 0, 0, 0, 0);

  return 0;
}
