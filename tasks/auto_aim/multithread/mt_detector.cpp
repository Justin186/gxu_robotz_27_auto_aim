#include "mt_detector.hpp"

#include <yaml-cpp/yaml.h>

#include <utility>

namespace auto_aim
{
namespace multithread
{

MultiThreadDetector::MultiThreadDetector(const std::string & config_path, bool debug)
: yolo_(config_path, debug)
{
  auto yaml = YAML::LoadFile(config_path);
  auto yolo_name = yaml["yolo_name"].as<std::string>();
  auto model_path = yaml[yolo_name + "_model_path"].as<std::string>();

  // 多线程检测器自己再拿一份引擎（yolo_ 那份只用来做后处理）
  BackendOptions options;
  options.model_path = model_path;
  options.input_width = 640;
  options.input_height = 640;
  options.input = ModelInput::BGR_IMAGE;
  options.device = yaml["device"] ? yaml["device"].as<std::string>() : std::string();
  options.name = "MultiThreadDetector";
  backend_ = create_backend(options);

  tools::logger()->info("[MultiThreadDetector] initialized !");
}

void MultiThreadDetector::push(cv::Mat img, std::chrono::steady_clock::time_point t)
{
  auto x_scale = static_cast<double>(640) / img.rows;
  auto y_scale = static_cast<double>(640) / img.cols;
  auto scale = std::min(x_scale, y_scale);
  auto h = static_cast<int>(img.rows * scale);
  auto w = static_cast<int>(img.cols * scale);

  // preproces
  auto input = cv::Mat(640, 640, CV_8UC3, cv::Scalar(0, 0, 0));
  auto roi = cv::Rect(0, 0, w, h);
  cv::resize(img, input(roi), {w, h});

  // 推理丢到后台线程，主线程可以继续抓图；结果在 pop()/debug_pop() 里等
  auto handle = std::make_shared<std::future<InferResult>>(std::async(
    std::launch::async, [this, input]() {
      std::lock_guard<std::mutex> lock(infer_mutex_);
      const auto output = backend_->infer(input);

      InferResult result;
      result.rows = output.rows;
      result.cols = output.cols;
      if (output.is_fp16()) {
        result.data.resize(output.count);
        fp16_to_fp32(output.fp16, result.data.data(), output.count);
      } else {
        result.data.assign(output.fp32, output.fp32 + output.count);
      }
      return result;
    }));

  queue_.push({img.clone(), t, std::move(handle)});
}

std::tuple<std::list<Armor>, std::chrono::steady_clock::time_point> MultiThreadDetector::pop()
{
  auto [img, t, handle] = queue_.pop();

  auto result = handle->get();
  cv::Mat output(result.rows, result.cols, CV_32F, result.data.data());

  auto x_scale = static_cast<double>(640) / img.rows;
  auto y_scale = static_cast<double>(640) / img.cols;
  auto scale = std::min(x_scale, y_scale);
  auto armors = yolo_.postprocess(scale, output, img, 0);  //暂不支持ROI

  return {std::move(armors), t};
}

std::tuple<cv::Mat, std::list<Armor>, std::chrono::steady_clock::time_point>
MultiThreadDetector::debug_pop()
{
  auto [img, t, handle] = queue_.pop();

  auto result = handle->get();
  cv::Mat output(result.rows, result.cols, CV_32F, result.data.data());

  auto x_scale = static_cast<double>(640) / img.rows;
  auto y_scale = static_cast<double>(640) / img.cols;
  auto scale = std::min(x_scale, y_scale);
  auto armors = yolo_.postprocess(scale, output, img, 0);  //暂不支持ROI

  return {img, std::move(armors), t};
}

}  // namespace multithread

}  // namespace auto_aim
