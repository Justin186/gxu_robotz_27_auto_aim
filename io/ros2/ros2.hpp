#ifndef IO__ROS2_HPP
#define IO__ROS2_HPP

#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>

#include <rclcpp/rclcpp.hpp>

#include <geometry_msgs/msg/twist.hpp>
#include <gxu_msgs/msg/game_status.hpp>
#include <gxu_msgs/msg/projectile_allowance.hpp>
#include <gxu_msgs/msg/rmuc_field_status.hpp>
#include <gxu_msgs/msg/rmul_field_status.hpp>
#include <gxu_msgs/msg/robot_buff.hpp>
#include <gxu_msgs/msg/robot_status.hpp>
#include <gxu_msgs/msg/sentry_cmd.hpp>
#include <gxu_msgs/msg/sentry_decision_status.hpp>
#include <gxu_msgs/msg/traverse_stance_cmd.hpp>
#include <gxu_msgs/msg/traverse_stance_status.hpp>

#include "io/gimbal/types.hpp"

namespace io
{
// 哨兵与导航之间的 ROS2 通信层。
//
// 裁判系统 / 决策相关话题统一走 gxu_msgs（2027 赛季决策·桥接·导航穿越链路的
// 接口包，源码在仓库 gxu_msgs/ 目录，与导航侧 git-alphabet/gxu_msgs 完全一致）。
// 话题名与 QoS 以 gxu_msgs/README.md 的"运行时话题契约"为准：
//   上行（视觉转发裁判数据）RELIABLE / VOLATILE / KEEP_LAST(1)
//   sentry_cmd 下行          RELIABLE / VOLATILE / KEEP_LAST(10)
//
// 话题名集中在 ros2.cpp 顶部，便于和导航那边对齐。
class ROS2
{
public:
  ROS2();
  ~ROS2();

  // ---------------- 发往导航 ----------------

  // 裁判系统 / 比赛状态（来自云台帧 D + 帧 F，按 gxu_msgs 契约拆分转发）
  void publish_referee(const NavFeedback & nav, const GameFeedback & game);

  // ---------------- 来自导航 ----------------

  // 底盘速度指令。取走之后会被清空；没有新指令时返回 nullopt。
  std::optional<geometry_msgs::msg::Twist> cmd_vel();

  // 哨兵决策指令（gxu_msgs/SentryCmd 0x0120），转发进帧 B
  gxu_msgs::msg::SentryCmd sentry_cmd() const;

  // 穿越姿态指令（traverse_stance_cmd），转发进帧 A 的 mode STANCE 位；取走即清空
  std::optional<gxu_msgs::msg::TraverseStanceCmd> traverse_stance_cmd();

  // 穿越姿态到位状态（帧 C state 映射 → traverse_stance_status）
  void publish_traverse_stance_status(uint8_t stance_status);

private:
  rclcpp::Node::SharedPtr node_;

  rclcpp::Publisher<gxu_msgs::msg::GameStatus>::SharedPtr game_status_publisher_;
  rclcpp::Publisher<gxu_msgs::msg::RobotStatus>::SharedPtr robot_status_publisher_;
  rclcpp::Publisher<gxu_msgs::msg::RobotBuff>::SharedPtr robot_buff_publisher_;
  rclcpp::Publisher<gxu_msgs::msg::ProjectileAllowance>::SharedPtr projectile_allowance_publisher_;
  rclcpp::Publisher<gxu_msgs::msg::SentryDecisionStatus>::SharedPtr
    sentry_decision_status_publisher_;
  rclcpp::Publisher<gxu_msgs::msg::RMUCFieldStatus>::SharedPtr rmuc_field_status_publisher_;
  rclcpp::Publisher<gxu_msgs::msg::RMULFieldStatus>::SharedPtr rmul_field_status_publisher_;

  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_subscription_;
  rclcpp::Subscription<gxu_msgs::msg::SentryCmd>::SharedPtr sentry_cmd_subscription_;
  rclcpp::Publisher<gxu_msgs::msg::TraverseStanceStatus>::SharedPtr
    traverse_stance_status_publisher_;
  rclcpp::Subscription<gxu_msgs::msg::TraverseStanceCmd>::SharedPtr
    traverse_stance_cmd_subscription_;

  mutable std::mutex cmd_vel_mutex_;
  std::optional<geometry_msgs::msg::Twist> latest_cmd_vel_;

  mutable std::mutex sentry_cmd_mutex_;
  gxu_msgs::msg::SentryCmd latest_sentry_cmd_;

  mutable std::mutex traverse_stance_cmd_mutex_;
  std::optional<gxu_msgs::msg::TraverseStanceCmd> latest_traverse_stance_cmd_;

  std::unique_ptr<std::thread> spin_thread_;

  // 是否是本对象完成了 rclcpp 初始化（决定析构时要不要 shutdown）
  bool owns_context_ = false;
};

}  // namespace io

#endif  // IO__ROS2_HPP
