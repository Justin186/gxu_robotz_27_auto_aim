#include "tasks/auto_aim/infer/backend.hpp"

// ============================================================================
// 整个项目里唯一一处按架构选后端的地方。
//
// 新增架构（如 arm）时只需要：
//   1. 新增 infer/backend_xxx.{hpp,cpp}，实现 IBackend
//   2. 在这里加一个 #elif
//   3. 顶层 CMakeLists 的 SP_ARCH 分支里定义对应宏、把源文件加进列表
// 上层（yolov5 / yolo11 / yolov8 / 打符 / 多线程检测器）完全不用动。
// ============================================================================

#if defined(SP_INFER_BACKEND_TENSORRT)
#include "tasks/auto_aim/infer/backend_tensorrt.hpp"
#elif defined(SP_INFER_BACKEND_OPENVINO)
#include "tasks/auto_aim/infer/backend_openvino.hpp"
#else
#error "没有选择推理后端：检查顶层 CMakeLists.txt 里的 SP_ARCH（x86 / jetson / arm）"
#endif

namespace auto_aim
{

std::unique_ptr<IBackend> create_backend(const BackendOptions & options)
{
#if defined(SP_INFER_BACKEND_TENSORRT)
  return std::make_unique<TensorRTBackend>(options);
#elif defined(SP_INFER_BACKEND_OPENVINO)
  return std::make_unique<OpenVINOBackend>(options);
#endif
}

const char * backend_name()
{
#if defined(SP_INFER_BACKEND_TENSORRT)
  return "TensorRT";
#elif defined(SP_INFER_BACKEND_OPENVINO)
  return "OpenVINO";
#endif
}

}  // namespace auto_aim
