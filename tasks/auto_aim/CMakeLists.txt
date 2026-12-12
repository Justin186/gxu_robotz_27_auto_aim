cmake_minimum_required(VERSION 3.16)

# 推理后端（OpenVINO / TensorRT）的查找由顶层 CMakeLists 按 SP_ARCH 统一处理，
# 这里只用 ${SP_INFER_LIBS}，不再写死。

add_subdirectory(planner/tinympc)

set(AUTO_AIM_SOURCES
    armor.cpp
    classifier.cpp
    detector.cpp
    solver.cpp
    aimer.cpp
    target.cpp
    tracker.cpp
    voter.cpp
    shooter.cpp
    yolo.cpp
    yolos/yolov5.cpp
    yolos/yolov8.cpp
    yolos/yolo11.cpp
    multithread/commandgener.cpp
    multithread/mt_detector.cpp
    planner/planner.cpp
    # 推理后端：工厂里按 SP_INFER_BACKEND_xxx 选实现
    infer/backend_factory.cpp
)

# 只编当前架构对应的那份后端实现。新增架构（arm）时在这里加一个分支。
if(SP_ARCH STREQUAL "jetson")
  list(APPEND AUTO_AIM_SOURCES
       infer/backend_tensorrt.cpp
       trt_infer.cpp)
elseif(SP_ARCH STREQUAL "x86")
  list(APPEND AUTO_AIM_SOURCES
       infer/backend_openvino.cpp)
else()
  message(FATAL_ERROR "SP_ARCH='${SP_ARCH}' 还没有对应的推理后端实现")
endif()

add_library(auto_aim OBJECT ${AUTO_AIM_SOURCES})

target_link_libraries(auto_aim io ${SP_INFER_LIBS} tinympcstatic)
