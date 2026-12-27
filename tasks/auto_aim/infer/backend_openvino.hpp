#ifndef AUTO_AIM__INFER__BACKEND_OPENVINO_HPP
#define AUTO_AIM__INFER__BACKEND_OPENVINO_HPP

#include <openvino/openvino.hpp>

#include <string>

#include "tasks/auto_aim/infer/backend.hpp"

namespace auto_aim
{

// x86（NUC / 开发机）上的推理后端。
//
// BGR_IMAGE 模式：模型外面套一层 PrePostProcessor（u8 NHWC BGR -> f32 NCHW RGB /255），
//                颜色转换与归一化交给 OpenVINO 插件做（核显上比在 CPU 上做快）。
// CHW_F32_RGB 模式：不做任何预处理声明，直接喂 f32 NCHW（打符的 IR 模型就是这种）。
//
// 设备选择沿用原来的策略：yaml 指定的设备 -> AUTO -> CPU。
// 注意：同一个实例内部只有一个 InferRequest，不要多线程并发调用。
class OpenVINOBackend : public IBackend
{
public:
  explicit OpenVINOBackend(const BackendOptions & options);

  int input_width() const override { return width_; }
  int input_height() const override { return height_; }
  std::pair<int, int> output_shape() const override { return {rows_, cols_}; }

  InferOutput infer(const cv::Mat & bgr) override;
  InferOutput infer_chw(const float * rgb_chw) override;

  // 实际编译成功的设备（可能因为 fallback 和请求的不一样）
  const std::string & device() const { return device_; }

private:
  InferOutput run();

  ov::Core core_;
  ov::CompiledModel model_;
  ov::InferRequest request_;
  int width_{0};
  int height_{0};
  int rows_{-1};
  int cols_{-1};
  ModelInput input_{ModelInput::BGR_IMAGE};
  std::string device_;
};

}  // namespace auto_aim

#endif  // AUTO_AIM__INFER__BACKEND_OPENVINO_HPP
