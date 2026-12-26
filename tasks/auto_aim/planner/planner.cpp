#include "planner.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>

#include "tools/math_tools.hpp"
#include "tools/trajectory.hpp"
#include "tools/yaml.hpp"

using namespace std::chrono_literals;

namespace auto_aim
{
Planner::Planner(const std::string & config_path)
{
  auto yaml = tools::load(config_path);
  yaw_offset_ = tools::read<double>(yaml, "yaw_offset") / 57.3;
  pitch_offset_ = tools::read<double>(yaml, "pitch_offset") / 57.3;
  fire_thresh_ = tools::read<double>(yaml, "fire_thresh");
  max_armor_angle_ = tools::read<double>(yaml, "max_armor_angle", 30.0) / 57.3;
  decision_speed_ = tools::read<double>(yaml, "decision_speed");
  high_speed_delay_time_ = tools::read<double>(yaml, "high_speed_delay_time");
  low_speed_delay_time_ = tools::read<double>(yaml, "low_speed_delay_time");
  defult_bullet_speed_ = tools::read<double>(yaml, "defult_bullet_speed", 22);
  air_resist_coeff_ = tools::read<double>(yaml, "air_resist_coeff", 0.0);
  shoot_offset_steps_ = tools::read<int>(yaml, "shoot_offset", 10);
  shoot_offset_steps_ = std::max(0, std::min(HORIZON - HALF_HORIZON - 1, shoot_offset_steps_));

  auto R_gimbal2imubody_data = tools::read<std::vector<double>>(yaml, "R_gimbal2imubody");
  R_gimbal2imubody_ = Eigen::Matrix<double, 3, 3, Eigen::RowMajor>(R_gimbal2imubody_data.data());

  if (yaml["muzzle_offset_m"]) {
    const auto offset = tools::read<std::vector<double>>(yaml, "muzzle_offset_m");
    if (offset.size() != 3) {
      throw std::invalid_argument("muzzle_offset_m must contain three components");
    }
    muzzle_offset_ = Eigen::Map<const Eigen::Vector3d>(offset.data());
    if (!muzzle_offset_.allFinite()) {
      throw std::invalid_argument("muzzle_offset_m must contain finite values");
    }
  }

  setup_yaw_solver(config_path);
  setup_pitch_solver(config_path);
}

std::optional<Planner::BallisticSolution> Planner::solve_ballistics(
  const Eigen::Vector3d & target, double bullet_speed) const
{
  constexpr int max_iterations = 8;
  constexpr double angle_tolerance = 1e-7;  // radians
  const bool has_offset = !muzzle_offset_.isZero(0.0);
  Eigen::Vector3d displacement = target;
  double previous_yaw = 0.0;
  double previous_pitch = 0.0;
  for (int iteration = 0; iteration <= max_iterations; ++iteration) {
    const double distance = displacement.head<2>().norm();
    if (!std::isfinite(distance) || distance <= 0.0 || !std::isfinite(bullet_speed) ||
        bullet_speed <= 0.0) {
      return std::nullopt;
    }
    const tools::Trajectory trajectory(bullet_speed, distance, displacement.z(), air_resist_coeff_);
    if (trajectory.unsolvable || !std::isfinite(trajectory.fly_time)) return std::nullopt;

    const double yaw = std::atan2(displacement.y(), displacement.x());
    const double pitch = trajectory.pitch;
    if (!has_offset ||
        (iteration > 0 && std::abs(tools::limit_rad(yaw - previous_yaw)) < angle_tolerance &&
         std::abs(pitch - previous_pitch) < angle_tolerance)) {
      return BallisticSolution{yaw, pitch, trajectory.fly_time};
    }

    // The offset is in the frame whose forward axis follows the commanded launch direction.
    const Eigen::Quaterniond aim_rotation =
      Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) *
      Eigen::AngleAxisd(-pitch, Eigen::Vector3d::UnitY());
    displacement = target - aim_rotation * muzzle_offset_;
    previous_yaw = yaw;
    previous_pitch = pitch;
  }
  return std::nullopt;
}

Eigen::Vector4d Planner::debug_xyza() const
{
  std::lock_guard<std::mutex> lock(debug_mtx_);
  return debug_xyza_;
}

Plan Planner::plan(
  Target target, double bullet_speed, double current_yaw, double current_pitch, double yaw_offset,
  double pitch_offset)
{
  // 电控反馈的弹速有效时优先使用，否则退回配置默认值
  if (!(bullet_speed > 5.0 && bullet_speed < 60.0)) {
    bullet_speed = defult_bullet_speed_;
  }

  // 1. Predict fly_time
  Eigen::Vector3d xyz = Eigen::Vector3d::Zero();
  auto min_dist = 1e10;
  for (auto & xyza : target.armor_xyza_list()) {
    auto dist = xyza.head<2>().norm();
    if (dist < min_dist) {
      min_dist = dist;
      xyz = xyza.head<3>();
    }
  }
  const auto flight = solve_ballistics(xyz, bullet_speed);
  if (!flight) return {false};
  target.predict(flight->fly_time);

  const int shoot_offset_ = shoot_offset_steps_;

  // 2. Get trajectory
  double yaw0;
  Trajectory traj;
  double current_armor_yaw;
  try {
    yaw0 = aim(target, bullet_speed, tracking_id_, true)(0); // 这里会传入并更新物理帧的 tracking_id_，并发布调试瞄准点
    traj = get_trajectory(target, yaw0, bullet_speed);

    target.predict(shoot_offset_ * DT);
    int temp_id = tracking_id_;
    aim(target, bullet_speed, temp_id);
    current_armor_yaw = last_aim_xyza_[3];
  } catch (const std::exception & e) {
    tools::logger()->warn("Unsolvable target {:.2f}", bullet_speed);
    return {false};
  }

  // 3. Solve yaw
  Eigen::VectorXd x0(2);
  x0 << traj(0, 0), traj(1, 0); // 恢复MPC原有的纯前馈平滑生成模式
  tiny_set_x0(yaw_solver_, x0);

  yaw_solver_->work->Xref = traj.block(0, 0, 2, HORIZON);
  tiny_solve(yaw_solver_);

  // 4. Solve pitch
  x0 << traj(2, 0), traj(3, 0);
  tiny_set_x0(pitch_solver_, x0);

  pitch_solver_->work->Xref = traj.block(2, 0, 2, HORIZON);
  tiny_solve(pitch_solver_);

  Plan plan;
  plan.control = true;

  plan.target_yaw = tools::limit_rad(traj(0, HALF_HORIZON) + yaw0);
  plan.target_pitch = traj(2, HALF_HORIZON);

  plan.yaw = tools::limit_rad(yaw_solver_->work->x(0, HALF_HORIZON) + yaw0);
  plan.yaw_vel = yaw_solver_->work->x(1, HALF_HORIZON);
  plan.yaw_acc = yaw_solver_->work->u(0, HALF_HORIZON);

  plan.pitch = pitch_solver_->work->x(0, HALF_HORIZON);
  plan.pitch_vel = pitch_solver_->work->x(1, HALF_HORIZON);
  plan.pitch_acc = pitch_solver_->work->u(0, HALF_HORIZON);

  // 补偿云台底层控制的稳态跟踪误差及弹道经验偏置，在此处外部加上
  // 从而使得 Rerun 中显示的 plan.yaw 依旧是纯净的目标轨迹，电控接收到的是带有稳态补偿的指令
  auto yaw_offset_from_gimbal = yaw_offset / 10.0 / 57.3;
  auto pitch_offset_from_gimbal = pitch_offset / 10.0 / 57.3;
  plan.v_yaw = tools::limit_rad(plan.yaw + yaw_offset_ + yaw_offset_from_gimbal);
  plan.v_pitch = plan.pitch + pitch_offset_ + pitch_offset_from_gimbal;

  auto center_yaw = std::atan2(target.ekf_x()[2], target.ekf_x()[0]);
  auto delta_angle = std::abs(tools::limit_rad(current_armor_yaw - center_yaw));

  double real_yaw_error = tools::limit_rad(current_yaw - plan.v_yaw);
  double real_pitch_error = current_pitch + plan.v_pitch;

  plan.fire =
    target.maneuver_ticks > 0 ? false :
    std::hypot(
      traj(0, HALF_HORIZON + shoot_offset_) - yaw_solver_->work->x(0, HALF_HORIZON + shoot_offset_),
      traj(2, HALF_HORIZON + shoot_offset_) -
        pitch_solver_->work->x(0, HALF_HORIZON + shoot_offset_)) < fire_thresh_ &&
    real_yaw_error < fire_thresh_ &&
    delta_angle < max_armor_angle_;

  return plan;
}

Plan Planner::plan(
  std::optional<Target> target, double bullet_speed, double current_yaw, double current_pitch,
  double yaw_offset, double pitch_offset,
  std::optional<std::chrono::steady_clock::time_point> current_time)
{
  if (!target.has_value()) return {false};

  double delay_time =
    std::abs(target->ekf_x()[7]) > decision_speed_ ? high_speed_delay_time_ : low_speed_delay_time_;

  auto base_time = current_time.value_or(std::chrono::steady_clock::now());
  auto future = base_time + std::chrono::microseconds(int(delay_time * 1e6));

  target->predict(future);

  return plan(*target, bullet_speed, current_yaw, current_pitch, yaw_offset, pitch_offset);
}

void Planner::setup_yaw_solver(const std::string & config_path)
{
  auto yaml = tools::load(config_path);
  auto max_yaw_acc = tools::read<double>(yaml, "max_yaw_acc");
  auto Q_yaw = tools::read<std::vector<double>>(yaml, "Q_yaw");
  auto R_yaw = tools::read<std::vector<double>>(yaml, "R_yaw");

  Eigen::MatrixXd A{{1, DT}, {0, 1}};
  Eigen::MatrixXd B{{0}, {DT}};
  Eigen::VectorXd f{{0, 0}};
  Eigen::Matrix<double, 2, 1> Q(Q_yaw.data());
  Eigen::Matrix<double, 1, 1> R(R_yaw.data());
  tiny_setup(&yaw_solver_, A, B, f, Q.asDiagonal(), R.asDiagonal(), 1.0, 2, 1, HORIZON, 0);

  Eigen::MatrixXd x_min = Eigen::MatrixXd::Constant(2, HORIZON, -1e17);
  Eigen::MatrixXd x_max = Eigen::MatrixXd::Constant(2, HORIZON, 1e17);
  Eigen::MatrixXd u_min = Eigen::MatrixXd::Constant(1, HORIZON - 1, -max_yaw_acc);
  Eigen::MatrixXd u_max = Eigen::MatrixXd::Constant(1, HORIZON - 1, max_yaw_acc);
  tiny_set_bound_constraints(yaw_solver_, x_min, x_max, u_min, u_max);

  yaw_solver_->settings->max_iter = 10;
}

void Planner::setup_pitch_solver(const std::string & config_path)
{
  auto yaml = tools::load(config_path);
  auto max_pitch_acc = tools::read<double>(yaml, "max_pitch_acc");
  auto Q_pitch = tools::read<std::vector<double>>(yaml, "Q_pitch");
  auto R_pitch = tools::read<std::vector<double>>(yaml, "R_pitch");

  Eigen::MatrixXd A{{1, DT}, {0, 1}};
  Eigen::MatrixXd B{{0}, {DT}};
  Eigen::VectorXd f{{0, 0}};
  Eigen::Matrix<double, 2, 1> Q(Q_pitch.data());
  Eigen::Matrix<double, 1, 1> R(R_pitch.data());
  tiny_setup(&pitch_solver_, A, B, f, Q.asDiagonal(), R.asDiagonal(), 1.0, 2, 1, HORIZON, 0);

  Eigen::MatrixXd x_min = Eigen::MatrixXd::Constant(2, HORIZON, -1e17);
  Eigen::MatrixXd x_max = Eigen::MatrixXd::Constant(2, HORIZON, 1e17);
  Eigen::MatrixXd u_min = Eigen::MatrixXd::Constant(1, HORIZON - 1, -max_pitch_acc);
  Eigen::MatrixXd u_max = Eigen::MatrixXd::Constant(1, HORIZON - 1, max_pitch_acc);
  tiny_set_bound_constraints(pitch_solver_, x_min, x_max, u_min, u_max);

  pitch_solver_->settings->max_iter = 10;
}

// 把"目标在哪"变成"云台该指向哪个角度"
Eigen::Matrix<double, 2, 1> Planner::aim(
  const Target & target, double bullet_speed, int & id_state, bool publish_debug)
{
  Eigen::Vector3d xyz;
  double yaw;
  auto target_armors = target.armor_xyza_list();
  auto center_yaw = std::atan2(target.ekf_x()[2], target.ekf_x()[0]);
  auto min_delta_angle = 1e10;
  int best_id = -1;

  for (size_t i = 0; i < target_armors.size(); i++) {
    auto & xyza = target_armors[i];
    auto delta_angle = std::abs(tools::limit_rad(xyza[3] - center_yaw));
    
    // 滞回机制：如果是当前正在跟踪的板子，赋予 0.08rad（约4.6°）的倾向性，防止目标抖动导致换板
    if (id_state == (int)i) {
      delta_angle -= 0.08;
    }

    if (delta_angle < min_delta_angle) {
      min_delta_angle = delta_angle;
      best_id = (int)i;
      xyz = xyza.head<3>();
      yaw = xyza[3];
    }
  }
  if (best_id < 0) throw std::runtime_error("No aim point");

  id_state = best_id; // 反馈更新选择的装甲板ID

  // 内部记录仅供同线程的plan()读取；只有实时瞄准处(publish_debug=true)才对外发布，
  // 避免get_trajectory()沿horizon扫掠的100+次中间预测值污染调试红框
  last_aim_xyza_ = Eigen::Vector4d(xyz.x(), xyz.y(), xyz.z(), yaw);
  if (publish_debug) {
    std::lock_guard<std::mutex> lock(debug_mtx_);
    debug_xyza_ = last_aim_xyza_;
  }

  return aim_xyz(xyz, bullet_speed);
}

Eigen::Matrix<double, 2, 1> Planner::aim_xyz(const Eigen::Vector3d & xyz, double bullet_speed) const
{
  const auto solution = solve_ballistics(xyz, bullet_speed);
  if (!solution) throw std::runtime_error("Unsolvable bullet trajectory!");

  const double yaw_world = tools::limit_rad(solution->yaw);
  Eigen::Vector3d v_world = tools::ypd2xyz({yaw_world, solution->pitch, 1.0});
  Eigen::Vector3d v_gimbal = R_gimbal2imubody_.transpose() * v_world;
  Eigen::Vector3d ypd_gimbal = tools::xyz2ypd(v_gimbal);

  return {ypd_gimbal[0], ypd_gimbal[1]};
}

// 供参考轨迹使用的连续 aim：在两块装甲板同样接近正对时按夹角差平滑混合，
// 避免换面在 MPC 的离散时间网格上产生 10ms 级的阶跃量化（yaw 小锯齿）。
Eigen::Matrix<double, 2, 1> Planner::smooth_aim(const Target & target, double bullet_speed) const
{
  const auto armors = target.armor_xyza_list();
  const auto center_yaw = std::atan2(target.ekf_x()[2], target.ekf_x()[0]);

  int best = -1;
  int second = -1;
  double best_delta = 1e10;
  double second_delta = 1e10;
  for (size_t i = 0; i < armors.size(); ++i) {
    const double delta = std::abs(tools::limit_rad(armors[i][3] - center_yaw));
    if (delta < best_delta) {
      second_delta = best_delta;
      second = best;
      best_delta = delta;
      best = static_cast<int>(i);
    } else if (delta < second_delta) {
      second_delta = delta;
      second = static_cast<int>(i);
    }
  }
  if (best < 0) throw std::runtime_error("No aim point");

  const auto best_aim = aim_xyz(armors[best].head<3>(), bullet_speed);

  constexpr double BLEND_RANGE = 0.08;  // rad
  const double diff = second_delta - best_delta;
  if (second < 0 || diff >= BLEND_RANGE) return best_aim;

  const auto second_aim = aim_xyz(armors[second].head<3>(), bullet_speed);
  const double w = 0.5 * (1.0 - diff / BLEND_RANGE);
  // yaw 用角度差混合，避免两块板瞄准角跨过 ±π 时直接线性平均产生尖峰
  Eigen::Matrix<double, 2, 1> blended;
  blended[0] =
    tools::limit_rad(best_aim[0] + w * tools::limit_rad(second_aim[0] - best_aim[0]));
  blended[1] = (1.0 - w) * best_aim[1] + w * second_aim[1];
  return blended;
}

Trajectory Planner::get_trajectory(Target target, double yaw0, double bullet_speed)
{
  Trajectory traj;

  target.predict(-DT * (HALF_HORIZON + 1));
  auto yaw_pitch_last = smooth_aim(target, bullet_speed);

  target.predict(DT);  // [0] = -HALF_HORIZON * DT -> [HHALF_HORIZON] = 0
  auto yaw_pitch = smooth_aim(target, bullet_speed);

  for (int i = 0; i < HORIZON; i++) {
    target.predict(DT);
    auto yaw_pitch_next = smooth_aim(target, bullet_speed);

    auto yaw_vel = tools::limit_rad(yaw_pitch_next(0) - yaw_pitch_last(0)) / (2 * DT);
    auto pitch_vel = (yaw_pitch_next(1) - yaw_pitch_last(1)) / (2 * DT);

    traj.col(i) << tools::limit_rad(yaw_pitch(0) - yaw0), yaw_vel, yaw_pitch(1), pitch_vel;

    yaw_pitch_last = yaw_pitch;
    yaw_pitch = yaw_pitch_next;
  }

  return traj;
}

}  // namespace auto_aim