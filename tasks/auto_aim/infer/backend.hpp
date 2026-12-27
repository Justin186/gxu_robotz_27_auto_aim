#ifndef AUTO_AIM__INFER__BACKEND_HPP
#define AUTO_AIM__INFER__BACKEND_HPP

#include <cstddef>
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>

#include <opencv2/core.hpp>

#include "tasks/auto_aim/infer/half.hpp"

namespace auto_aim
{

// ============================================================================
// 推理后端抽象
//
// 目标：yolo 各实现（yolov5 / yolo11 / yolov8 / 打符）只关心
//       「BGR 图 -> 网络输出张量」，不关心底下是 OpenVINO 还是 TensorRT。
//
// 后端由 SP_ARCH 在编译期选定（见顶层 CMakeLists）：
//   SP_ARCH=x86     -> SP_INFER_BACKEND_OPENVINO
//   SP_ARCH=jetson  -> SP_INFER_BACKEND_TENSORRT
//   SP_ARCH=arm     -> 以后新增 backend_xxx.cpp + 一个 #elif 即可
//
// 选择点只有一处：infer/backend_factory.cpp
// ============================================================================

// 网络输出视图。
// 指针指向后端内部缓冲，**下一次推理提交后失效**，不要长期持有。
// 引擎输出 fp16 时走 fp16 分支（yolov5 有专门的 fp16 解析路径，省一次整块转换）。
struct InferOutput
{
  const float * fp32{nullptr};
  const uint16_t * fp16{nullptr};
  int rows{0};     // 属性维：yolov5 -> 22，yolo11 -> 50，yolov8 -> 14，打符 -> 50
  int cols{0};     // 候选框数：25200 / 8400 / 3549
  size_t count{0};

  bool is_fp16() const { return fp16 != nullptr; }

  // fp32 时是零拷贝视图；fp16 时新建一个 CV_32F 并转换。
  // 需要按行迭代（如 yolo11/yolov8 的 parse）时用这个；yolov5 优先用 fp16 分支。
  cv::Mat to_mat() const
  {
    if (fp32) return cv::Mat(rows, cols, CV_32F, const_cast<float *>(fp32));
    if (!fp16) throw std::runtime_error("InferOutput: 空输出");

    cv::Mat mat(rows, cols, CV_32F);
    fp16_to_fp32(fp16, mat.ptr<float>(), count);
    return mat;
  }
};

// 模型的输入约定。两种模型在仓库里都存在，所以后端要支持两种。
enum class ModelInput
{
  // 调用方给 input_width × input_height 的 BGR 图，后端负责转成引擎输入。
  // OpenVINO 走 u8 NHWC + PrePostProcessor（GPU 侧做颜色/归一化，x86 上最快）。
  BGR_IMAGE,
  // 调用方给已经归一化好、RGB 顺序的 float CHW（由 cv::dnn::blobFromImage 之类生成）。
  // 打符的 IR 模型没有预处理声明，用这个。
  CHW_F32_RGB,
};

struct BackendOptions
{
  std::string model_path;
  int input_width{0};
  int input_height{0};
  ModelInput input{ModelInput::BGR_IMAGE};

  // 下面两项只有 OpenVINO 后端会用（TensorRT 后端忽略）
  std::string device;      // "" 表示用 yaml 里的 device
  int infer_threads{0};    // >0 且 device=CPU 时限制线程并绑到 E 核

  std::string name{"YOLO"};  // 日志标识
};

class IBackend
{
public:
  virtual ~IBackend() = default;

  virtual int input_width() const = 0;
  virtual int input_height() const = 0;

  // 输出形状（属性维, 候选框数），构造后即可用；上层拿它预留容器。
  // 遇到动态维时返回 {-1, -1}，运行时以 InferOutput 为准。
  virtual std::pair<int, int> output_shape() const = 0;

  // 同步推理。按 BackendOptions::input 选对应的那个：
  //   BGR_IMAGE   -> infer(bgr)
  //   CHW_F32_RGB -> infer_chw(rgb_chw)
  // 用错会抛 std::logic_error。
  virtual InferOutput infer(const cv::Mat & bgr)
  {
    (void)bgr;
    throw std::logic_error("该推理后端不接受 BGR 图输入");
  }

  virtual InferOutput infer_chw(const float * rgb_chw)
  {
    (void)rgb_chw;
    throw std::logic_error("该推理后端不接受 CHW float 输入");
  }
};

// 按当前编译配置创建后端（唯一一处后端选择）
std::unique_ptr<IBackend> create_backend(const BackendOptions & options);

// 当前编译进去的后端名字，日志用
const char * backend_name();

}  // namespace auto_aim

#endif  // AUTO_AIM__INFER__BACKEND_HPP
