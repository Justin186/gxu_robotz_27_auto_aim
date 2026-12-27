cmake_minimum_required(VERSION 3.16)

# 推理后端（OpenVINO / TensorRT）的查找由顶层 CMakeLists 按 SP_ARCH 统一处理，
# 这里只用 ${SP_INFER_LIBS}，不再写死。

add_library(omniperception OBJECT 
    decider.cpp
    perceptron.cpp
)
target_link_libraries(omniperception ${SP_INFER_LIBS})
