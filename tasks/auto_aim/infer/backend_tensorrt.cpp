#include "tasks/auto_aim/infer/backend_tensorrt.hpp"

#include <stdexcept>

#include "tools/logger.hpp"

namespace auto_aim
{

TensorRTBackend::TensorRTBackend(const BackendOptions & options)
: width_(options.input_width), height_(options.input_height), input_(options.input)
{
  if (!options.device.empty() || options.infer_threads > 0) {
    tools::logger()->info(
      "{}: Jetson 上 device / infer_threads 不生效（只有一块 GPU）", options.name);
  }

  trt_ = std::make_unique<TRTInfer>(options.model_path);
  trt_->bind(width_, height_, 3);

  const auto matrix_shape = output_matrix_shape(trt_->output_dims());
  rows_ = matrix_shape.first;
  cols_ = matrix_shape.second;
  count_ = trt_->output_element_count();
  output_is_fp16_ = trt_->output_is_fp16();

  if (output_is_fp16_) {
    output_fp16_.resize(count_);
  } else {
    output_fp32_.resize(count_);
  }

  if (input_ == ModelInput::BGR_IMAGE) {
    input_buffer_.resize(static_cast<size_t>(3) * width_ * height_);
    for (int i = 0; i < 256; ++i) {
      input_lut_[static_cast<size_t>(i)] = static_cast<float>(i) / 255.0f;
    }
  }

  tools::logger()->info(
    "{}: TensorRT 后端就绪，模型 {}（{}x{}，输出 {}x{}{}）", options.name, options.model_path,
    width_, height_, rows_, cols_, output_is_fp16_ ? " fp16" : " fp32");
}

InferOutput TensorRTBackend::run(const float * input_chw)
{
  InferOutput result;
  if (output_is_fp16_) {
    trt_->infer(input_chw, output_fp16_.data(), width_, height_, 3);
    result.fp16 = output_fp16_.data();
  } else {
    trt_->infer(input_chw, output_fp32_.data(), width_, height_, 3);
    result.fp32 = output_fp32_.data();
  }
  result.rows = rows_;
  result.cols = cols_;
  result.count = count_;
  return result;
}

InferOutput TensorRTBackend::infer(const cv::Mat & bgr)
{
  if (input_ != ModelInput::BGR_IMAGE) {
    throw std::logic_error("TensorRT 后端：这个模型要求 CHW float 输入，请用 infer_chw()");
  }
  if (bgr.type() != CV_8UC3 || bgr.rows != height_ || bgr.cols != width_) {
    throw std::invalid_argument("TensorRT 后端：输入图尺寸 / 类型不对");
  }

  // BGR HWC(u8) -> RGB CHW(f32)，全程查表
  const int channel_stride = width_ * height_;
  float * r_channel = input_buffer_.data();
  float * g_channel = r_channel + channel_stride;
  float * b_channel = g_channel + channel_stride;
  for (int y = 0; y < height_; ++y) {
    const auto * row = bgr.ptr<cv::Vec3b>(y);
    const int base = y * width_;
    for (int x = 0; x < width_; ++x) {
      const cv::Vec3b & px = row[x];
      r_channel[base + x] = input_lut_[px[2]];
      g_channel[base + x] = input_lut_[px[1]];
      b_channel[base + x] = input_lut_[px[0]];
    }
  }

  return run(input_buffer_.data());
}

InferOutput TensorRTBackend::infer_chw(const float * rgb_chw)
{
  if (input_ != ModelInput::CHW_F32_RGB) {
    throw std::logic_error("TensorRT 后端：这个模型要求 BGR 图输入，请用 infer()");
  }

  return run(rgb_chw);
}

}  // namespace auto_aim
