# 哨兵（42mm）
# 编译：自瞄 + 打符 + 全向感知 + rerun 调试 + 测试 + 标定
#
#   cmake -B build -DROBOT=sentry
#
# 需要预先安装 rerun_sdk（因为 BUILD_DEBUG=ON）
# ROS2 导航通信默认关着：开发机上没装 ROS2 时配置会卡在 find_package(ament_cmake)。
# 装好 ROS2 humble 后把下面的 BUILD_NAV 改回 ON，才会编出 sentry 可执行文件。
#
# 注意：io/ros2/ros2.cpp 顶部那几个话题名是占位值，等导航那边把接口定下来后
# 改那几个常量即可；src/sentry*.cpp 的流程和全向感知也仍需按 27 赛季的方案调整。
set(BUILD_AUTO_AIM        ON  CACHE BOOL "自瞄核心")
set(BUILD_AUTO_BUFF       ON  CACHE BOOL "打符")
set(BUILD_OMNIPERCEPTION  ON  CACHE BOOL "全向感知（哨兵）")
set(BUILD_NAV             OFF  CACHE BOOL "ROS2 通信（哨兵导航 / ROS2 仿真桥）")
set(BUILD_SIM             OFF CACHE BOOL "仿真接口（共享内存 / 仿真 IMU）")
set(BUILD_DEBUG           ON  CACHE BOOL "调试可视化（rerun，需预先安装 SDK）")
set(BUILD_TESTS           ON  CACHE BOOL "测试程序与调试工具")
set(BUILD_CALIBRATION     ON  CACHE BOOL "标定程序")

# 目标架构 / 推理后端（见顶层 CMakeLists 里的 SP_ARCH）
set(SP_ARCH               "x86" CACHE STRING "目标架构：x86（OpenVINO）/ jetson（TensorRT）/ arm（未实现）")

# 云台串口（与电控的约定，见 io/gimbal/protocol.hpp / types.hpp）
# 哨兵的云台串口上多一条 nav 帧通道（底盘速度 + 比赛状态）
set(GIMBAL_PROTOCOL       "sentry" CACHE STRING "云台串口协议")
set(GIMBAL_HAS_OFFSET     OFF  CACHE BOOL "反馈帧带 yaw/pitch 偏置（45 字节；OFF 为 43 字节）")
