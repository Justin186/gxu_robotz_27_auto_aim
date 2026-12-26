#ifndef AUTO_AIM__INFER__BACKEND_TENSORRT_HPP
#define AUTO_AIM__INFER__BACKEND_TENSORRT_HPP

#include <array>
#include <cstdint>
#include <memory>
#include <vector>

#include "tasks/auto_aim/infer/backend.hpp"
#include "tasks/auto_aim/trt_infer.hpp"

namespace auto_aim
{

// Jetson 上的推理后端。
//
// BGR_IMAGE 模式：自己把 BGR 图按 RGB /255 打包成 CHW（用 0~255 -> float 查表，
//                省掉逐像素除法），再交给 TensorRT。引擎输出 fp16 时直接返回
//                fp16 视图，yolov5 那边有专门的 fp16 解析路径，省一次整块转换。
// CHW_F32_RGB 模式：调用方已经打包好，直接送进引擎。
//
// device / infer_threads 在 Jetson 上没有意义，忽略。
class TensorRTBackend : public IBackend
{
public:
  explicit TensorRTBackend(const BackendOptions & options);

  int input_width() const override { return width_; }
  int input_height() const override { return height_; }
  std::pair<int, int> output_shape() const override { return {rows_, cols_}; }

  InferOutput infer(const cv::Mat & bgr) override;
  InferOutput infer_chw(const float * rgb_chw) override;

  bool output_is_fp16() const { return output_is_fp16_; }

private:
  InferOutput run(const float * input_chw);

  std::unique_ptr<TRTInfer> trt_;
  int width_{0};
  int height_{0};
  int rows_{0};
  int cols_{0};
  size_t count_{0};
  ModelInput input_{ModelInput::BGR_IMAGE};
  bool output_is_fp16_{false};

  std::vector<float> input_buffer_;         // BGR_IMAGE 模式下自己打包用
  std::array<float, 256> input_lut_{};      // 0~255 -> /255
  std::vector<float> output_fp32_;
  std::vector<uint16_t> output_fp16_;
};

}  // namespace auto_aim

#endif  // AUTO_AIM__INFER__BACKEND_TENSORRT_HPP
