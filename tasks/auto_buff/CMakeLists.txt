cmake_minimum_required(VERSION 3.16)

# 推理后端（OpenVINO / TensorRT）的查找由顶层 CMakeLists 按 SP_ARCH 统一处理，
# 这里只用 ${SP_INFER_LIBS}，不再写死。
find_package(Ceres REQUIRED)

add_library(auto_buff OBJECT 
    buff_type.cpp
    buff_detector.cpp
    buff_solver.cpp
    buff_aimer.cpp
    buff_target.cpp
    yolo11_buff.cpp
)

target_link_libraries(auto_buff auto_aim ${SP_INFER_LIBS} ${CERES_LIBRARIES})
