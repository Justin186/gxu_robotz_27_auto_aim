#include "tasks/auto_aim/infer/backend_openvino.hpp"

#include <stdexcept>
#include <utility>

#include "tools/logger.hpp"

namespace auto_aim
{

OpenVINOBackend::OpenVINOBackend(const BackendOptions & options)
: width_(options.input_width), height_(options.input_height), input_(options.input)
{
  auto model = core_.read_model(options.model_path);

  if (input_ == ModelInput::BGR_IMAGE) {
    // 让插件负责 u8 NHWC BGR -> f32 NCHW RGB /255
    ov::preprocess::PrePostProcessor ppp(model);
    auto & input = ppp.input();

    input.tensor()
      .set_element_type(ov::element::u8)
      .set_shape({1, height_, width_, 3})
      .set_layout("NHWC")
      .set_color_format(ov::preprocess::ColorFormat::BGR);

    input.model().set_layout("NCHW");

    input.preprocess()
      .convert_element_type(ov::element::f32)
      .convert_color(ov::preprocess::ColorFormat::RGB)
      .scale(255.0);

    model = ppp.build();
  }

  // 尝试用户指定的设备，失败时自动 fallback：指定 -> AUTO -> CPU。
  // 典型场景：yaml 写了 device: GPU，但机器上没装 OpenVINO GPU 插件。
  const std::string wanted = options.device.empty() ? "AUTO" : options.device;
  const int infer_threads = options.infer_threads;

  auto try_compile = [&](const std::string & dev) {
    try {
      if (infer_threads > 0 && dev == "CPU")
        // inference_num_threads 是 CPU 插件专属选项，GPU/AUTO 不接受；
        // 限线程并固定到 E 核，把 P 核留给主循环和导航
        model_ = core_.compile_model(
          model, dev, ov::num_streams(1), ov::inference_num_threads(infer_threads),
          ov::hint::scheduling_core_type(ov::hint::SchedulingCoreType::ECORE_ONLY));
      else
        model_ = core_.compile_model(
          model, dev, ov::hint::performance_mode(ov::hint::PerformanceMode::LATENCY));
      return true;
    } catch (const ov::Exception & e) {
      tools::logger()->warn("{}: compile_model on device '{}' failed: {}", options.name, dev, e.what());
      return false;
    }
  };

  if (!try_compile(wanted)) {
    tools::logger()->warn("{}: falling back to AUTO", options.name);
    if (!try_compile("AUTO")) {
      tools::logger()->warn("{}: falling back to CPU", options.name);
      if (!try_compile("CPU")) throw;
      device_ = "CPU";
    } else {
      device_ = "AUTO";
    }
  } else {
    device_ = wanted;
  }

  request_ = model_.create_infer_request();

  // 输出形状用于上层预留容器；动态维留给运行时
  const auto out_shape = model_.output().get_shape();
  if (out_shape.size() >= 3) {
    rows_ = static_cast<int>(out_shape[out_shape.size() - 2]);
    cols_ = static_cast<int>(out_shape[out_shape.size() - 1]);
  } else if (out_shape.size() == 2) {
    rows_ = static_cast<int>(out_shape[0]);
    cols_ = static_cast<int>(out_shape[1]);
  }

  tools::logger()->info(
    "{}: OpenVINO 后端就绪，模型 {}（{}x{}，device={}）", options.name, options.model_path,
    width_, height_, device_);
}

InferOutput OpenVINOBackend::run()
{
  request_.infer();

  const auto output = request_.get_output_tensor();
  const auto shape = output.get_shape();

  InferOutput result;
  result.fp32 = output.data<const float>();

  if (shape.size() >= 3) {
    result.rows = static_cast<int>(shape[shape.size() - 2]);
    result.cols = static_cast<int>(shape[shape.size() - 1]);
  } else if (shape.size() == 2) {
    result.rows = static_cast<int>(shape[0]);
    result.cols = static_cast<int>(shape[1]);
  } else {
    throw std::runtime_error("OpenVINO 后端：输出维度太少");
  }

  result.count = 1;
  for (const auto dim : shape) result.count *= static_cast<size_t>(dim);

  return result;
}

InferOutput OpenVINOBackend::infer(const cv::Mat & bgr)
{
  if (input_ != ModelInput::BGR_IMAGE) {
    throw std::logic_error("OpenVINO 后端：这个模型要求 CHW float 输入，请用 infer_chw()");
  }
  if (bgr.type() != CV_8UC3 || bgr.rows != height_ || bgr.cols != width_) {
    throw std::invalid_argument("OpenVINO 后端：输入图尺寸 / 类型不对");
  }

  // 张量只是视图，set_input_tensor 会把数据拷进请求缓冲
  ov::Tensor tensor(
    ov::element::u8, {1, static_cast<size_t>(height_), static_cast<size_t>(width_), 3},
    bgr.data);
  request_.set_input_tensor(tensor);

  return run();
}

InferOutput OpenVINOBackend::infer_chw(const float * rgb_chw)
{
  if (input_ != ModelInput::CHW_F32_RGB) {
    throw std::logic_error("OpenVINO 后端：这个模型要求 BGR 图输入，请用 infer()");
  }

  ov::Tensor tensor(
    ov::element::f32,
    {1, 3, static_cast<size_t>(height_), static_cast<size_t>(width_)},
    const_cast<float *>(rgb_chw));
  request_.set_input_tensor(tensor);

  return run();
}

}  // namespace auto_aim
