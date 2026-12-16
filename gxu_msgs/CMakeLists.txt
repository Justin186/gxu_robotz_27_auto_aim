cmake_minimum_required(VERSION 3.8)
project(gxu_msgs)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  # ── 2027 协议公共消息（RMUL / RMUC 共用）──
  "msg/common/GameStatus.msg"
  "msg/common/RobotStatus.msg"
  "msg/common/RobotBuff.msg"
  "msg/common/ProjectileAllowance.msg"
  "msg/common/SentryDecisionStatus.msg"
  "msg/common/SentryCmd.msg"
  "msg/common/TraverseStanceCmd.msg"
  "msg/common/TraverseStanceStatus.msg"
  # ── RMUL 专用消息 ──
  "msg/rmul/RMULFieldStatus.msg"
  # ── RMUC 专用消息 ──
  "msg/rmuc/RMUCFieldStatus.msg"
  "msg/rmuc/RMUCOperatorCmd.msg"
  "msg/rmuc/RMUCEnemyTracks.msg"
  DEPENDENCIES std_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
