#include "ros2.hpp"

namespace io
{
// ============================================================================
// 与导航节点约定的话题名
//
// ★ 集中在这里，等导航那边把接口定下来后改这几个常量即可。
//   裁判系统相关话题按 gxu_msgs/README.md 的"运行时话题契约"命名。
// ============================================================================
namespace
{
constexpr char kCmdVelTopic[] = "cmd_vel";
constexpr char kSentryCmdTopic[] = "sentry_cmd";
constexpr char kGameStatusTopic[] = "game_status";
constexpr char kRobotStatusTopic[] = "robot_status";
constexpr char kRobotBuffTopic[] = "robot_buff";
constexpr char kProjectileAllowanceTopic[] = "projectile_allowance";
constexpr char kSentryDecisionStatusTopic[] = "sentry_decision_status";
constexpr char kRmucFieldStatusTopic[] = "rmuc_field_status";
constexpr char kRmulFieldStatusTopic[] = "rmul_field_status";
constexpr char kTraverseStanceCmdTopic[] = "traverse_stance_cmd";
constexpr char kTraverseStanceStatusTopic[] = "traverse_stance_status";

// gxu_msgs 契约：上行话题 QoS = RELIABLE / VOLATILE / KEEP_LAST(1)
rclcpp::QoS upstream_qos() { return rclcpp::QoS(1); }
}  // namespace

ROS2::ROS2()
{
  // 调用方的 main 没有调 rclcpp::init，这里按需补上
  if (!rclcpp::contexts::get_global_default_context()->is_valid()) {
    int argc = 0;
    char ** argv = nullptr;
    rclcpp::init(argc, argv);
    owns_context_ = true;
  }

  node_ = std::make_shared<rclcpp::Node>("sentry_ros2");

  // ---------------- 发布 ----------------
  game_status_publisher_ =
    node_->create_publisher<gxu_msgs::msg::GameStatus>(kGameStatusTopic, upstream_qos());
  robot_status_publisher_ =
    node_->create_publisher<gxu_msgs::msg::RobotStatus>(kRobotStatusTopic, upstream_qos());
  robot_buff_publisher_ =
    node_->create_publisher<gxu_msgs::msg::RobotBuff>(kRobotBuffTopic, upstream_qos());
  projectile_allowance_publisher_ =
    node_->create_publisher<gxu_msgs::msg::ProjectileAllowance>(
      kProjectileAllowanceTopic, upstream_qos());
  sentry_decision_status_publisher_ =
    node_->create_publisher<gxu_msgs::msg::SentryDecisionStatus>(
      kSentryDecisionStatusTopic, upstream_qos());
  rmuc_field_status_publisher_ =
    node_->create_publisher<gxu_msgs::msg::RMUCFieldStatus>(kRmucFieldStatusTopic, upstream_qos());
  rmul_field_status_publisher_ =
    node_->create_publisher<gxu_msgs::msg::RMULFieldStatus>(kRmulFieldStatusTopic, upstream_qos());
  traverse_stance_status_publisher_ =
    node_->create_publisher<gxu_msgs::msg::TraverseStanceStatus>(
      kTraverseStanceStatusTopic, upstream_qos());

  // ---------------- 订阅 ----------------
  cmd_vel_subscription_ = node_->create_subscription<geometry_msgs::msg::Twist>(
    kCmdVelTopic, 10, [this](geometry_msgs::msg::Twist::SharedPtr msg) {
      std::lock_guard<std::mutex> lock(cmd_vel_mutex_);
      latest_cmd_vel_ = *msg;
    });

  // gxu_msgs 契约：sentry_cmd 下行 QoS = RELIABLE / VOLATILE / KEEP_LAST(10)
  sentry_cmd_subscription_ = node_->create_subscription<gxu_msgs::msg::SentryCmd>(
    kSentryCmdTopic, rclcpp::QoS(10),
    [this](gxu_msgs::msg::SentryCmd::SharedPtr msg) {
      std::lock_guard<std::mutex> lock(sentry_cmd_mutex_);
      latest_sentry_cmd_ = *msg;
    });

  // 穿越姿态指令（下行，KEEP_LAST(1)）
  traverse_stance_cmd_subscription_ =
    node_->create_subscription<gxu_msgs::msg::TraverseStanceCmd>(
      kTraverseStanceCmdTopic, rclcpp::QoS(1),
      [this](gxu_msgs::msg::TraverseStanceCmd::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(traverse_stance_cmd_mutex_);
        latest_traverse_stance_cmd_ = *msg;
      });

  // 订阅回调要靠 spin 驱动
  spin_thread_ = std::make_unique<std::thread>([this]() { rclcpp::spin(node_); });
}

ROS2::~ROS2()
{
  if (owns_context_) {
    // shutdown 之后 rclcpp::spin 会返回，线程随之退出
    rclcpp::shutdown();
  }
  if (spin_thread_ && spin_thread_->joinable()) {
    spin_thread_->join();
  }
}

void ROS2::publish_referee(const NavFeedback & nav, const GameFeedback & game)
{
  const auto stamp = node_->now();

  // 比赛阶段与剩余时间（0x0001）
  gxu_msgs::msg::GameStatus gs;
  gs.header.stamp = stamp;
  gs.game_progress = nav.game_progress;
  gs.stage_remain_time = nav.stage_remain_time;
  game_status_publisher_->publish(gs);

  // 本机核心状态（0x0201/0x0202/0x0208 聚合）
  gxu_msgs::msg::RobotStatus robot;
  robot.header.stamp = stamp;
  robot.current_hp = nav.current_hp;
  robot.shooter_heat = nav.shooter_17mm_barrel_heat;
  robot.ammo_allow = nav.projectile_allowance_17mm;
  robot.is_attacked = nav.is_attacked;
  // 帧 D（V1.5）尚未携带裁判 0x0201 的 robot_id，先按 0=未知 发；
  // 等电控在帧 D 的 reserved 里补上后再解码填入（导航靠它判断红蓝方）
  robot.robot_id = 0;
  robot_status_publisher_->publish(robot);

  // 实时增益（0x0204）
  gxu_msgs::msg::RobotBuff buff;
  buff.header.stamp = stamp;
  buff.recovery_buff = nav.recovery_buff;
  buff.cooling_buff = nav.cooling_buff;
  buff.defence_buff = nav.defence_buff;
  buff.vulnerability_buff = nav.vuln_buff;
  buff.attack_buff = nav.attack_buff;
  robot_buff_publisher_->publish(buff);

  // 允许发弹量与金币（0x0208）
  gxu_msgs::msg::ProjectileAllowance pa;
  pa.header.stamp = stamp;
  pa.ammo_17mm = nav.projectile_allowance_17mm;
  pa.remaining_coins = nav.coins;
  pa.fortress_ammo = nav.fortress_ammo;
  projectile_allowance_publisher_->publish(pa);

  // 哨兵自主决策信息同步（0x020D）
  gxu_msgs::msg::SentryDecisionStatus decision;
  decision.header.stamp = stamp;
  decision.current_posture = nav.current_posture;
  decision.enhanced_stance_active = nav.enhanced_stance;
  decision.is_out_of_combat = nav.out_of_combat;
  decision.remote_ammo_count = nav.remote_ammo_count;
  decision.remote_heal_count = nav.remote_heal_count;
  decision.exchanged_ammo_total = nav.exchanged_ammo_total;
  decision.can_activate_energy = false;  // 帧 D 未带，保持 false
  decision.remaining_energy_pct = 0;
  sentry_decision_status_publisher_->publish(decision);

  // RMUC 建筑状态（帧 E，game_type == 1）
  gxu_msgs::msg::RMUCFieldStatus field;
  field.header.stamp = stamp;
  field.outpost_hp = game.outpost_hp;
  field.base_hp = game.base_hp;
  field.enemy_outpost_status = game.enemy_outpost_status;
  field.big_energy_status = 0;  // 帧 E 未带，保持 0
  rmuc_field_status_publisher_->publish(field);

  // RMUL 中心增益区（帧 E，game_type == 0）
  gxu_msgs::msg::RMULFieldStatus rmul;
  rmul.header.stamp = stamp;
  rmul.center_zone_status = game.center_zone_status;
  rmul_field_status_publisher_->publish(rmul);
}

std::optional<geometry_msgs::msg::Twist> ROS2::cmd_vel()
{
  std::lock_guard<std::mutex> lock(cmd_vel_mutex_);
  auto out = latest_cmd_vel_;
  latest_cmd_vel_.reset();
  return out;
}

gxu_msgs::msg::SentryCmd ROS2::sentry_cmd() const
{
  std::lock_guard<std::mutex> lock(sentry_cmd_mutex_);
  return latest_sentry_cmd_;
}

std::optional<gxu_msgs::msg::TraverseStanceCmd> ROS2::traverse_stance_cmd()
{
  std::lock_guard<std::mutex> lock(traverse_stance_cmd_mutex_);
  auto out = latest_traverse_stance_cmd_;
  latest_traverse_stance_cmd_.reset();
  return out;
}

void ROS2::publish_traverse_stance_status(uint8_t stance_status)
{
  gxu_msgs::msg::TraverseStanceStatus msg;
  msg.header.stamp = node_->now();
  msg.stance_status = stance_status;
  traverse_stance_status_publisher_->publish(msg);
}

}  // namespace io
