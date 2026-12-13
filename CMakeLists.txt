cmake_minimum_required(VERSION 3.16.3)

project(sp_vision)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_BUILD_TYPE Release)
message(STATUS "--------------------CMAKE_BUILD_TYPE: ${CMAKE_BUILD_TYPE}--------------------")

# ============================================================================
# 兵种预设（可选，只是给下面的开关填默认值）
#
#   cmake -B build -DROBOT=hero          # 重装
#   cmake -B build -DROBOT=infantry      # 步兵（轮腿 / 狗洞共用）
#   cmake -B build -DROBOT=sentry        # 哨兵
#   cmake -B build -DROBOT=sim           # 仿真
#   cmake -B build -DROBOT=dev           # 开发机（全开）
#   cmake -B build                       # 默认组合
#
# 命令行显式指定的 -DBUILD_xxx=ON/OFF 优先于预设。
# 想完全手动控制就用 -DROBOT=custom。
# ============================================================================

# 自动发现 cmake/presets/ 下的所有 *.cmake：
# 新增一个兵种预设只需往那个目录丢一个文件，这里不用改。
file(GLOB _preset_names RELATIVE "${CMAKE_SOURCE_DIR}/cmake/presets"
     "${CMAKE_SOURCE_DIR}/cmake/presets/*.cmake")
list(TRANSFORM _preset_names REPLACE "\\.cmake$" "")

set(ROBOT "custom" CACHE STRING "兵种预设（可选值见 cmake/presets/ 目录）")
set_property(CACHE ROBOT PROPERTY STRINGS custom ${_preset_names})

# 受预设管理的开关。预设里它们是 set(X ... CACHE ...)，而 CMake 的规矩是 cache
# 里已有同名项就跳过 —— 于是同一个 build 目录里（1）换 -DROBOT、（2）改预设文件，
# 都不会生效，而且不报错，静默地按旧值继续编。这两种情况下面都显式处理。
set(SP_PRESET_MANAGED
  BUILD_AUTO_AIM
  BUILD_AUTO_BUFF
  BUILD_OMNIPERCEPTION
  BUILD_NAV
  BUILD_SIM
  BUILD_DEBUG
  BUILD_TESTS
  BUILD_CALIBRATION
  GIMBAL_PROTOCOL
  GIMBAL_HAS_OFFSET
  SP_ARCH)

# 记录上一次应用过的兵种 / 预设文件哈希。
#
# 注意：INTERNAL 类型的缓存项每次 set 都会覆盖，所以必须先判断是否已存在，
# 否则这两行会把上一次的记录清空，检测永远不触发。
if(NOT DEFINED SP_APPLIED_ROBOT)
  set(SP_APPLIED_ROBOT "" CACHE INTERNAL "上一次应用过的兵种预设")
endif()
if(NOT DEFINED SP_APPLIED_PRESET_HASH)
  set(SP_APPLIED_PRESET_HASH "" CACHE INTERNAL "上一次应用过的预设文件哈希")
endif()

if(NOT ROBOT STREQUAL "custom")
  set(_preset "${CMAKE_SOURCE_DIR}/cmake/presets/${ROBOT}.cmake")
  if(NOT EXISTS "${_preset}")
    message(FATAL_ERROR "未知兵种预设 '${ROBOT}'，可选: custom;${_preset_names}")
  endif()

  # 用内容哈希而不是修改时间来判定：touch、切分支都不该触发重置。
  file(MD5 "${_preset}" _preset_hash)

  set(_reset_reason "")
  if(NOT SP_APPLIED_ROBOT STREQUAL "" AND NOT SP_APPLIED_ROBOT STREQUAL ROBOT)
    set(_reset_reason "兵种预设由 '${SP_APPLIED_ROBOT}' 切换为 '${ROBOT}'")
  elseif(NOT SP_APPLIED_PRESET_HASH STREQUAL ""
         AND NOT SP_APPLIED_PRESET_HASH STREQUAL _preset_hash)
    set(_reset_reason "预设文件 cmake/presets/${ROBOT}.cmake 已改动")
  endif()

  if(NOT _reset_reason STREQUAL "")
    # 清掉上一次预设写进 cache 的值，下面 include 时才会按当前预设重新写入。
    message(STATUS "${_reset_reason}，重置其管理的开关")
    message(STATUS "  注意：命令行里附带的 -DBUILD_xxx 覆盖也会被重置；如需要请再跑一次 cmake")
    foreach(_v IN LISTS SP_PRESET_MANAGED)
      unset(${_v} CACHE)
    endforeach()
  endif()

  include("${_preset}")
  set(SP_APPLIED_ROBOT "${ROBOT}" CACHE INTERNAL "上一次应用过的兵种预设" FORCE)
  set(SP_APPLIED_PRESET_HASH "${_preset_hash}" CACHE INTERNAL "上一次应用过的预设文件哈希" FORCE)
  message(STATUS "--------------------应用兵种预设: ${ROBOT}--------------------")
endif()

# ============================================================================
# 功能开关
# ============================================================================
option(BUILD_AUTO_AIM       "自瞄核心"                            ON)
option(BUILD_AUTO_BUFF      "打符"                                ON)
option(BUILD_OMNIPERCEPTION "全向感知（哨兵）"                     ON)
option(BUILD_NAV            "ROS2 通信（哨兵导航 / ROS2 仿真桥）"    ON)
option(BUILD_SIM            "仿真接口（共享内存 / 仿真 IMU）"        OFF)
option(BUILD_DEBUG          "调试可视化（rerun，需预先安装 SDK）"    OFF)
option(BUILD_TESTS          "测试程序与调试工具"                    ON)
option(BUILD_CALIBRATION    "标定程序"                             ON)

# ---- 云台串口协议（编译期选择，见 io/gimbal/protocol.hpp）----
#   standard  26 赛季标准协议（重装 / 轮腿步兵 / 狗洞步兵共用）
#   sentry    标准协议的视觉帧 + 一条 nav 帧通道（同一个串口，另一种帧头）
# 预设会自动带上对应值（见 cmake/presets/*.cmake）。
set(GIMBAL_PROTOCOL "standard" CACHE STRING "云台串口协议")
set_property(CACHE GIMBAL_PROTOCOL PROPERTY STRINGS standard sentry)

# 反馈帧里带不带 yaw/pitch 稳态补偿偏置 —— 决定上行帧是 45 字节还是 43 字节。
# 电控没实现这两个字节时必须关掉，否则整帧错位（症状：收不到帧或 CRC 一直失败）。
option(GIMBAL_HAS_OFFSET "云台反馈帧里带 yaw/pitch 稳态补偿偏置" ON)

# ---- 目标架构 / 推理后端（编译期定死，不做运行时切换）----
#   x86     开发机 / NUC：OpenVINO（CPU / 核显）
#   jetson  Jetson Nano 等 aarch64 + CUDA：TensorRT
#   arm     预留，还没有对应的推理后端实现
# 预设会自动带上对应的值（infantry3 = jetson，其余 = x86）。
set(SP_ARCH "x86" CACHE STRING "目标架构：x86（OpenVINO）/ jetson（TensorRT）/ arm（未实现）")
set_property(CACHE SP_ARCH PROPERTY STRINGS x86 jetson arm)

# ---- 开关之间的依赖约束：早报错，别拖到链接阶段 ----
if(BUILD_AUTO_BUFF AND NOT BUILD_AUTO_AIM)
  message(FATAL_ERROR "BUILD_AUTO_BUFF 依赖 BUILD_AUTO_AIM（auto_buff 链接了 auto_aim）")
endif()
if(BUILD_OMNIPERCEPTION AND NOT BUILD_AUTO_AIM)
  message(FATAL_ERROR "BUILD_OMNIPERCEPTION 依赖 BUILD_AUTO_AIM")
endif()
if(BUILD_NAV AND NOT BUILD_AUTO_AIM)
  message(FATAL_ERROR "BUILD_NAV（哨兵）依赖 BUILD_AUTO_AIM")
endif()

# ============================================================================
# 基础依赖（任何配置都需要）
# ============================================================================
find_package(OpenCV REQUIRED)
find_package(fmt REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(spdlog REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(nlohmann_json REQUIRED)

# ============================================================================
# 重依赖：按需查找，不用就不找
# ============================================================================

# ---- 推理后端：自瞄 / 打符 / 全向感知 都要用，由 SP_ARCH 决定 ----
# 子目录里统一用 ${SP_INFER_LIBS} 链接，不再各自 find_package。
# 同时定义 SP_INFER_BACKEND_xxx 宏，tasks/auto_aim/infer/backend_factory.cpp
# 靠它选具体后端实现；新增架构时这里加一个分支 + 那边加一个 #elif 即可。
if(BUILD_AUTO_AIM OR BUILD_AUTO_BUFF OR BUILD_OMNIPERCEPTION)
  if(SP_ARCH STREQUAL "x86")
    # 不写死版本和路径，交给 find_package 走标准搜索：
    #   - apt 安装的会落在 /usr/lib/cmake/openvino<版本>/
    #   - Intel 官方压缩包解压后在 /opt/intel/<版本>/runtime/cmake/ 也能被找到
    # 特殊情况用 -DOpenVINO_DIR=<你的路径> 指定
    find_package(OpenVINO REQUIRED)
    set(SP_INFER_LIBS openvino::runtime)
    add_compile_definitions(SP_INFER_BACKEND_OPENVINO)
    message(STATUS "推理后端: OpenVINO (${OpenVINO_DIR})")
  elseif(SP_ARCH STREQUAL "jetson")
    # Jetson 上只有 CUDA + TensorRT，不装 OpenVINO
    # 这里不用 find_package(CUDAToolkit)：那个模块要 CMake >= 3.17，
    # JetPack 自带的 cmake 版本不够，直接按路径找头文件与 cudart 更稳。
    find_path(SP_CUDA_INCLUDE_DIR cuda_runtime_api.h
      HINTS /usr/local/cuda/include /usr/include /usr/include/aarch64-linux-gnu)
    find_library(SP_CUDART_LIBRARY cudart
      HINTS /usr/local/cuda/lib64 /usr/lib /usr/local/lib /usr/lib/aarch64-linux-gnu)
    find_path(SP_TENSORRT_INCLUDE_DIR NvInfer.h
      HINTS /usr/include /usr/local/include /usr/include/aarch64-linux-gnu
            /opt/nvidia/tensorrt/include)
    find_library(SP_TENSORRT_LIBRARY nvinfer
      HINTS /usr/lib /usr/local/lib /usr/lib/aarch64-linux-gnu /opt/nvidia/tensorrt/lib)
    find_library(SP_TENSORRT_PARSER nvonnxparser
      HINTS /usr/lib /usr/local/lib /usr/lib/aarch64-linux-gnu /opt/nvidia/tensorrt/lib)
    if(NOT SP_CUDA_INCLUDE_DIR OR NOT SP_CUDART_LIBRARY)
      message(FATAL_ERROR
        "SP_ARCH=jetson 需要 CUDA runtime，但没找到 cuda_runtime_api.h / cudart。\n"
        "  头文件: ${SP_CUDA_INCLUDE_DIR}\n"
        "  cudart: ${SP_CUDART_LIBRARY}\n"
        "JetPack 一般自带在 /usr/local/cuda；自定义安装用 "
        "-DSP_CUDA_INCLUDE_DIR=... -DSP_CUDART_LIBRARY=... 指定。")
    endif()
    if(NOT SP_TENSORRT_INCLUDE_DIR OR NOT SP_TENSORRT_LIBRARY OR NOT SP_TENSORRT_PARSER)
      message(FATAL_ERROR
        "SP_ARCH=jetson 需要 TensorRT，但没找到 NvInfer.h / nvinfer / nvonnxparser。\n"
        "  头文件: ${SP_TENSORRT_INCLUDE_DIR}\n"
        "  nvinfer: ${SP_TENSORRT_LIBRARY}\n"
        "  nvonnxparser: ${SP_TENSORRT_PARSER}\n"
        "如果是自编译的 TensorRT，用 -DSP_TENSORRT_INCLUDE_DIR=... 指定；"
        "库路径一般是 /usr/lib/aarch64-linux-gnu。")
    endif()
    add_compile_definitions(SP_INFER_BACKEND_TENSORRT)
    set(SP_INFER_LIBS ${SP_TENSORRT_LIBRARY} ${SP_TENSORRT_PARSER} ${SP_CUDART_LIBRARY})
    include_directories(${SP_CUDA_INCLUDE_DIR} ${SP_TENSORRT_INCLUDE_DIR})
    message(STATUS "推理后端: TensorRT (${SP_TENSORRT_LIBRARY})")
  elseif(SP_ARCH STREQUAL "arm")
    message(FATAL_ERROR
      "SP_ARCH=arm 的推理后端还没实现：目前只有 x86（OpenVINO）和 jetson（TensorRT）。")
  else()
    message(FATAL_ERROR "未知的 SP_ARCH='${SP_ARCH}'，可选: x86 / jetson / arm")
  endif()
endif()

# ---- Ceres：只有打符的弹道求解用 ----
if(BUILD_AUTO_BUFF)
  find_package(Ceres REQUIRED)
endif()

# ---- rerun：只有调试可视化用（需要预先安装，见 readme）----
if(BUILD_DEBUG)
  find_package(rerun_sdk REQUIRED)
endif()

# ---- ROS2：只有 BUILD_NAV 时才需要 ----
if(BUILD_NAV)
  find_package(ament_cmake REQUIRED)
  find_package(rclcpp REQUIRED)
  find_package(std_msgs REQUIRED)
  find_package(sensor_msgs REQUIRED)
  find_package(cv_bridge REQUIRED)
  find_package(geometry_msgs REQUIRED)
  find_package(tf2_ros REQUIRED)
  find_package(tf2_geometry_msgs REQUIRED)
  find_package(rosidl_typesupport_cpp REQUIRED)
  set(rm_interfaces_DIR ${CMAKE_SOURCE_DIR}/rm_interfaces/share/rm_interfaces/cmake)
  find_package(rm_interfaces REQUIRED)

  # ---- gxu_msgs：本仓库的 ROS2 消息源码包（2027 赛季决策/桥接/导航穿越链路）----
  # 与导航侧 (git-alphabet/gxu_msgs) 完全一致，ROS2 类型才能匹配。
  set(_local_gxu_msgs_dir
      "${CMAKE_SOURCE_DIR}/gxu_msgs_install/gxu_msgs/share/gxu_msgs/cmake")
  if(EXISTS "${_local_gxu_msgs_dir}/gxu_msgsConfig.cmake")
    set(gxu_msgs_DIR "${_local_gxu_msgs_dir}" CACHE PATH "本仓库 gxu_msgs 的 CMake 配置目录" FORCE)
  else()
    unset(gxu_msgs_DIR CACHE)
  endif()
  list(PREPEND CMAKE_PREFIX_PATH "${CMAKE_SOURCE_DIR}/gxu_msgs_install/gxu_msgs")
  find_package(gxu_msgs QUIET)
  if(NOT gxu_msgs_FOUND)
    message(FATAL_ERROR
      "找不到 gxu_msgs。它是本仓库的源码包，请先构建：\n"
      "  colcon build --packages-select gxu_msgs --base-paths gxu_msgs \\\n"
      "               --install-base gxu_msgs_install --build-base gxu_msgs_build")
  endif()

  message(STATUS "ROS2: 已启用导航通信相关代码")
endif()

include_directories(${EIGEN3_INCLUDE_DIR})
include_directories(${OpenCV_INCLUDE_DIRS})
include_directories(${PROJECT_SOURCE_DIR})

# ============================================================================
# 子目录
# ============================================================================
add_subdirectory(tools)
add_subdirectory(io)

add_executable(navigation_sender tools/navigation_sender.cpp)
target_link_libraries(navigation_sender PRIVATE navigation_protocol)

if(BUILD_AUTO_AIM)
  add_subdirectory(tasks/auto_aim)
endif()
if(BUILD_AUTO_BUFF)
  add_subdirectory(tasks/auto_buff)
endif()
if(BUILD_OMNIPERCEPTION)
  add_subdirectory(tasks/omniperception)
endif()

# ============================================================================
# 可执行文件
# ============================================================================

# ---- 自瞄主程序（重装 / 步兵 / 哨兵）----
if(BUILD_AUTO_AIM)
  add_executable(standard src/standard.cpp)
  target_link_libraries(standard ${OpenCV_LIBS} fmt::fmt yaml-cpp auto_aim tools io)

  add_executable(auto_aim_mpc src/auto_aim_mpc.cpp)
  target_link_libraries(auto_aim_mpc ${OpenCV_LIBS} fmt::fmt yaml-cpp auto_aim tools io)

endif()

# ---- 需要同时用到 自瞄 + 打符 的程序 ----
if(BUILD_AUTO_AIM AND BUILD_AUTO_BUFF)
  add_executable(mt_standard src/mt_standard.cpp)
  target_link_libraries(mt_standard ${OpenCV_LIBS} fmt::fmt yaml-cpp auto_aim auto_buff tools io)

  add_executable(standard_mpc src/standard_mpc.cpp)
  target_link_libraries(standard_mpc ${OpenCV_LIBS} fmt::fmt yaml-cpp auto_aim auto_buff tools io)

endif()

# ---- 打符 ----
if(BUILD_AUTO_BUFF)
  add_executable(auto_buff_debug src/auto_buff_debug.cpp)
  target_link_libraries(auto_buff_debug ${OpenCV_LIBS} fmt::fmt yaml-cpp auto_aim auto_buff tools io ${CERES_LIBRARIES})

  add_executable(auto_buff_debug_mpc src/auto_buff_debug_mpc.cpp)
  target_link_libraries(auto_buff_debug_mpc ${OpenCV_LIBS} fmt::fmt yaml-cpp auto_aim auto_buff tools io ${CERES_LIBRARIES})
endif()

# ---- 仿真 ----
if(BUILD_SIM)
  add_executable(auto_aim_sim_shm src/auto_aim_sim_shm.cpp)
  target_link_libraries(auto_aim_sim_shm ${OpenCV_LIBS} fmt::fmt yaml-cpp auto_aim tools io)

  # 标定采图（仿真版）：图像与云台姿态都来自共享内存，真机版是 capture_gimbal。
  # 挂在 BUILD_SIM 而不是 BUILD_CALIBRATION —— sim 预设默认关标定程序，
  # 但这个工具本来就是仿真调试用的。
  add_executable(capture_gimbal_sim calibration/capture_gimbal_sim.cpp)
  target_link_libraries(capture_gimbal_sim ${OpenCV_LIBS} fmt::fmt tools io)

  if(BUILD_NAV)
    add_executable(auto_aim_sim src/auto_aim_sim.cpp)
    target_link_libraries(auto_aim_sim ${OpenCV_LIBS} fmt::fmt yaml-cpp auto_aim tools io)
  endif()
endif()

# ---- 哨兵 ----
if(BUILD_NAV AND BUILD_OMNIPERCEPTION)
  # 27 赛季主程序。原来的 sentry_bp / sentry_debug / sentry_multithread
  # 是同济遗留、从未启用，已删除；调试图等主程序上机跑通后再按实际需要加。
  add_executable(sentry src/sentry.cpp)
  target_link_libraries(sentry ${OpenCV_LIBS} fmt::fmt yaml-cpp auto_aim omniperception tools io)

  # 无侧向感知版哨兵：与 sentry 同一条编译条件（同一批配置下一起编出来），
  # 但代码里不接左/右 USB 相机，所以不链接 omniperception。
  add_executable(sentry_no_omni src/sentry_no_omni.cpp)
  target_link_libraries(sentry_no_omni ${OpenCV_LIBS} fmt::fmt yaml-cpp auto_aim tools io)
  if(BUILD_DEBUG)
    target_link_libraries(sentry_no_omni rerun_sdk)
    target_compile_definitions(sentry_no_omni PRIVATE USE_RERUN)
  endif()
endif()

# ---- 调试可视化（rerun）----
if(BUILD_DEBUG)
  if(BUILD_AUTO_AIM)
    add_executable(auto_aim_debug_mpc src/auto_aim_debug_mpc.cpp)
    target_link_libraries(auto_aim_debug_mpc ${OpenCV_LIBS} fmt::fmt yaml-cpp auto_aim tools io rerun_sdk)

    add_executable(auto_aim_debug_offline src/auto_aim_debug_offline.cpp)
    target_link_libraries(auto_aim_debug_offline ${OpenCV_LIBS} fmt::fmt yaml-cpp auto_aim tools io rerun_sdk)
  endif()

  # 哨兵自瞄调试版：MPC + Rerun 可视化 + 哨兵通信/ROS2（无侧向感知）
  if(BUILD_AUTO_AIM AND BUILD_NAV)
    add_executable(sentry_debug_mpc src/sentry_debug_mpc.cpp)
    target_link_libraries(sentry_debug_mpc ${OpenCV_LIBS} fmt::fmt yaml-cpp auto_aim tools io rerun_sdk)
  endif()
endif()

# ============================================================================
# 标定程序
# ============================================================================
if(BUILD_CALIBRATION)
  add_executable(capture calibration/capture.cpp)
  add_executable(calibrate_camera calibration/calibrate_camera.cpp)
  add_executable(calibrate_camera_chessboard calibration/calibrate_camera_chessboard.cpp)
  add_executable(calibrate_handeye calibration/calibrate_handeye.cpp)
  add_executable(calibrate_handeye_chessboard calibration/calibrate_handeye_chessboard.cpp)
  add_executable(calibrate_robotworld_handeye calibration/calibrate_robotworld_handeye.cpp)
  add_executable(split_video calibration/split_video.cpp)
  add_executable(ypr_to_rotation_matrix calibration/ypr_to_rotation_matrix.cpp)

  target_link_libraries(capture ${OpenCV_LIBS} fmt::fmt tools io)
  target_link_libraries(calibrate_camera ${OpenCV_LIBS} fmt::fmt yaml-cpp tools)
  target_link_libraries(calibrate_camera_chessboard ${OpenCV_LIBS} fmt::fmt yaml-cpp tools)
  target_link_libraries(calibrate_handeye ${OpenCV_LIBS} fmt::fmt yaml-cpp tools)
  target_link_libraries(calibrate_handeye_chessboard ${OpenCV_LIBS} fmt::fmt yaml-cpp tools)
  target_link_libraries(calibrate_robotworld_handeye ${OpenCV_LIBS} fmt::fmt yaml-cpp tools)
  target_link_libraries(split_video ${OpenCV_LIBS} fmt::fmt tools)
  target_link_libraries(ypr_to_rotation_matrix ${OpenCV_LIBS} fmt::fmt tools)

  # capture_gimbal 用真相机 + 真云台（configs/calibration.yaml）。
  # 仿真版是另一个文件 calibration/capture_gimbal_sim.cpp，挂在 BUILD_SIM 下。
  add_executable(capture_gimbal calibration/capture_gimbal.cpp)
  target_link_libraries(capture_gimbal ${OpenCV_LIBS} fmt::fmt tools io)
endif()

# ============================================================================
# 测试与调试工具
# ============================================================================
if(BUILD_TESTS)
  # ---- 只需要 tools + io ----
  foreach(tgt camera_test cboard_test fire_test gimbal_response_test
              multi_usbcamera_test usbcamera_test)
    add_executable(${tgt} tests/${tgt}.cpp)
    target_link_libraries(${tgt} ${OpenCV_LIBS} fmt::fmt yaml-cpp tools io)
  endforeach()

  # ---- 云台 + 底盘通信联调：导航通道只有哨兵协议才有 ----
  if(GIMBAL_PROTOCOL STREQUAL "sentry")
    add_executable(communication_test tests/communication_test.cpp)
    target_link_libraries(communication_test ${OpenCV_LIBS} fmt::fmt yaml-cpp tools io)
  endif()

  # ---- 需要 auto_aim ----
  if(BUILD_AUTO_AIM)
    foreach(tgt auto_aim_test camera_detect_test camera_detect_distance_test
                camera_thread_test detector_video_test usbcamera_detect_test
                handeye_test minimum_vision_system gimbal_test
                planner_test planner_test_offline)
      add_executable(${tgt} tests/${tgt}.cpp)
      target_link_libraries(${tgt} ${OpenCV_LIBS} fmt::fmt yaml-cpp tools io auto_aim)
    endforeach()

    add_executable(auto_aim_debug_solver src/auto_aim_debug_solver.cpp)
    target_link_libraries(auto_aim_debug_solver ${OpenCV_LIBS} fmt::fmt yaml-cpp auto_aim tools io)

    add_executable(mt_auto_aim_debug src/mt_auto_aim_debug.cpp)
    target_link_libraries(mt_auto_aim_debug ${OpenCV_LIBS} fmt::fmt yaml-cpp auto_aim tools io)

    if(BUILD_SIM)
      add_executable(shm_test tests/shm_test.cpp)
      target_link_libraries(shm_test ${OpenCV_LIBS} fmt::fmt yaml-cpp tools io auto_aim)
    endif()
  endif()

  # ---- 需要 auto_buff ----
  if(BUILD_AUTO_BUFF)
    add_executable(auto_buff_test tests/auto_buff_test.cpp)
    target_link_libraries(auto_buff_test ${OpenCV_LIBS} fmt::fmt yaml-cpp auto_aim auto_buff tools io)
  endif()

  # ---- 主相机 + 左右 USB 多线程推理联调（需要 auto_aim + omniperception）----
  if(BUILD_AUTO_AIM AND BUILD_OMNIPERCEPTION)
    add_executable(multithread_perception_test tests/multithread_perception_test.cpp)
    target_link_libraries(multithread_perception_test
      ${OpenCV_LIBS} fmt::fmt yaml-cpp tools io auto_aim omniperception)
    if(BUILD_DEBUG)
      target_link_libraries(multithread_perception_test rerun_sdk)
      target_compile_definitions(multithread_perception_test PRIVATE USE_RERUN)
    endif()
  endif()

  # ---- 哨兵主程序的调试版：逻辑同 src/sentry.cpp ----
  if(BUILD_NAV AND BUILD_OMNIPERCEPTION)
    add_executable(sentry_debug tests/sentry_debug.cpp)
    target_link_libraries(sentry_debug
      ${OpenCV_LIBS} fmt::fmt yaml-cpp auto_aim omniperception tools io)
  endif()

  # ---- 需要 ROS2 ----
  if(BUILD_NAV)
    foreach(tgt subscribe_test topic_loop_test)
      add_executable(${tgt} tests/${tgt}.cpp)
      target_link_libraries(${tgt} ${OpenCV_LIBS} fmt::fmt tools io)
    endforeach()
  endif()
endif()

# ============================================================================
# ROS2 程序需要能找到 rm_interfaces 的动态库（dlopen 加载 typesupport 时）
# ============================================================================
if(BUILD_NAV)
  function(sp_link_ros2_rpath tgt)
    if(TARGET ${tgt})
      target_link_options(${tgt} PRIVATE "-Wl,-rpath,${CMAKE_SOURCE_DIR}/rm_interfaces/lib")
      target_link_options(${tgt} PRIVATE "-Wl,-rpath,${CMAKE_SOURCE_DIR}/gxu_msgs_install/gxu_msgs/lib")
      # target_link_options(${tgt} PRIVATE "-Wl,--disable-new-dtags")
    endif()
  endfunction()

  foreach(tgt subscribe_test topic_loop_test
              sentry sentry_no_omni
              standard standard_mpc mt_auto_aim_debug
              auto_aim_sim auto_aim_sim_shm
              sentry_debug_mpc)
    sp_link_ros2_rpath(${tgt})
  endforeach()
endif()

# ============================================================================
# 配置摘要
# ============================================================================
message(STATUS "")
message(STATUS "==================== 构建配置 ====================")
message(STATUS "  架构 SP_ARCH                 : ${SP_ARCH}")
message(STATUS "  自瞄 BUILD_AUTO_AIM          : ${BUILD_AUTO_AIM}")
message(STATUS "  打符 BUILD_AUTO_BUFF         : ${BUILD_AUTO_BUFF}")
message(STATUS "  全向感知 BUILD_OMNIPERCEPTION: ${BUILD_OMNIPERCEPTION}")
message(STATUS "  ROS2 BUILD_NAV               : ${BUILD_NAV}")
message(STATUS "  仿真 BUILD_SIM               : ${BUILD_SIM}")
message(STATUS "  调试 BUILD_DEBUG             : ${BUILD_DEBUG}")
message(STATUS "  测试 BUILD_TESTS             : ${BUILD_TESTS}")
message(STATUS "  标定 BUILD_CALIBRATION       : ${BUILD_CALIBRATION}")
message(STATUS "=================================================")
message(STATUS "")
