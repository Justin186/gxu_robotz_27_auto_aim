#include "yolov5.hpp"

#include <fmt/chrono.h>
#include <yaml-cpp/yaml.h>

#include <cmath>
#include <filesystem>
#include <string>
#include <utility>
#include <vector>

#include "tools/img_tools.hpp"
#include "tools/logger.hpp"

namespace auto_aim
{

YOLOV5::YOLOV5(
  const std::string & config_path, bool debug, const std::string & device, int infer_threads,
  const std::string & model_path)
: debug_(debug), detector_(config_path, false)
{
  auto yaml = YAML::LoadFile(config_path);

  model_path_ = model_path.empty() ? yaml["yolov5_model_path"].as<std::string>() : model_path;
  binary_threshold_ = yaml["threshold"].as<double>();
  min_confidence_ = yaml["min_confidence"].as<double>();
  int x = 0, y = 0, width = 0, height = 0;
  x = yaml["roi"]["x"].as<int>();
  y = yaml["roi"]["y"].as<int>();
  width = yaml["roi"]["width"].as<int>();
  height = yaml["roi"]["height"].as<int>();
  use_roi_ = yaml["use_roi"].as<bool>();
  use_traditional_ = yaml["use_traditional"].as<bool>();
  roi_ = cv::Rect(x, y, width, height);
  offset_ = cv::Point2f(x, y);

  save_path_ = "imgs";
  std::filesystem::create_directory(save_path_);

  // 推理后端由编译期 SP_ARCH 决定（x86 = OpenVINO，jetson = TensorRT），
  // 这里只管把模型和输入尺寸告诉它。
  BackendOptions options;
  options.model_path = model_path_;
  options.input_width = 640;
  options.input_height = 640;
  options.input = ModelInput::BGR_IMAGE;
  // device / infer_threads 只有 OpenVINO 后端会用到（侧向相机限线程等），
  // TensorRT 后端会忽略它们
  options.device =
    !device.empty() ? device
                    : (yaml["device"] ? yaml["device"].as<std::string>() : std::string());
  options.infer_threads = infer_threads;
  options.name = "YOLOV5";
  backend_ = create_backend(options);

  letterbox_buffer_ = cv::Mat(640, 640, CV_8UC3, cv::Scalar(0, 0, 0));

  // 按输出列数（候选框数）预留，解析时不用反复扩容
  const auto output_shape = backend_->output_shape();
  if (output_shape.second > 0) {
    const auto reserve = static_cast<size_t>(output_shape.second);
    parse_color_ids_.reserve(reserve);
    parse_num_ids_.reserve(reserve);
    parse_confidences_.reserve(reserve);
    parse_boxes_.reserve(reserve);
    parse_keypoints_.reserve(reserve);
  }
}

std::list<Armor> YOLOV5::detect(const cv::Mat & raw_img, int frame_count)
{
  return detect_impl(raw_img, frame_count, nullptr);
}

std::list<Armor> YOLOV5::detect(const cv::Mat & raw_img, int frame_count, cv::Mat & out_debug_img)
{
  return detect_impl(raw_img, frame_count, &out_debug_img);
}

std::list<Armor> YOLOV5::detect_impl(const cv::Mat & raw_img, int frame_count, cv::Mat * out_debug_img)
{
  if (raw_img.empty()) {
    tools::logger()->warn("Empty img!, camera drop!");
    return std::list<Armor>();
  }

  cv::Mat bgr_img;
  if (use_roi_) {
    if (roi_.width == -1) {  // -1 表示该维度不裁切
      roi_.width = raw_img.cols;
    }
    if (roi_.height == -1) {  // -1 表示该维度不裁切
      roi_.height = raw_img.rows;
    }
    bgr_img = raw_img(roi_);
  } else {
    bgr_img = raw_img;
  }

  const int input_width = backend_->input_width();
  const int input_height = backend_->input_height();
  auto x_scale = static_cast<double>(input_height) / bgr_img.rows;
  auto y_scale = static_cast<double>(input_width) / bgr_img.cols;
  auto scale = std::min(x_scale, y_scale);
  auto h = static_cast<int>(bgr_img.rows * scale);
  auto w = static_cast<int>(bgr_img.cols * scale);

  // letterbox：左上角对齐，其余补 0
  auto roi = cv::Rect(0, 0, w, h);
  letterbox_buffer_.setTo(cv::Scalar(0, 0, 0));
  cv::resize(bgr_img, letterbox_buffer_(roi), {w, h});

  const auto output = backend_->infer(letterbox_buffer_);

  if (output.is_fp16()) {
    return parse_fp16(
      scale, output.fp16, output.rows, output.cols, raw_img, frame_count, out_debug_img);
  }

  auto output_mat = output.to_mat();
  return parse(scale, output_mat, raw_img, frame_count, out_debug_img);
}

std::list<Armor> YOLOV5::parse(
  double scale, cv::Mat & output, const cv::Mat & bgr_img, int frame_count, cv::Mat * out_debug_img)
{
  // for each row: xywh + classes
  parse_color_ids_.clear();
  parse_num_ids_.clear();
  parse_confidences_.clear();
  parse_boxes_.clear();
  parse_keypoints_.clear();

  // sigmoid 单调，先用 logit 阈值筛掉绝大部分候选，省掉 exp
  const float score_logit_threshold =
    static_cast<float>(std::log(score_threshold_ / (1.0 - score_threshold_)));

  for (int r = 0; r < output.rows; ++r) {
    const float * row = output.ptr<float>(r);
    const float raw_score = row[8];
    if (raw_score < score_logit_threshold) continue;

    const float score = static_cast<float>(sigmoid(raw_score));

    int color_id = 0;
    float color_max = row[9];
    for (int i = 1; i < 4; ++i) {
      if (row[9 + i] > color_max) {
        color_max = row[9 + i];
        color_id = i;
      }
    }

    int class_id = 0;
    float class_max = row[13];
    for (int i = 1; i < 9; ++i) {
      if (row[13 + i] > class_max) {
        class_max = row[13 + i];
        class_id = i;
      }
    }

    std::array<cv::Point2f, 4> keypoints{
      cv::Point2f(row[0] / scale, row[1] / scale),
      cv::Point2f(row[6] / scale, row[7] / scale),
      cv::Point2f(row[4] / scale, row[5] / scale),
      cv::Point2f(row[2] / scale, row[3] / scale)};

    float min_x = keypoints[0].x;
    float max_x = keypoints[0].x;
    float min_y = keypoints[0].y;
    float max_y = keypoints[0].y;
    for (size_t i = 1; i < keypoints.size(); ++i) {
      min_x = std::min(min_x, keypoints[i].x);
      max_x = std::max(max_x, keypoints[i].x);
      min_y = std::min(min_y, keypoints[i].y);
      max_y = std::max(max_y, keypoints[i].y);
    }

    parse_color_ids_.emplace_back(color_id);
    parse_num_ids_.emplace_back(class_id);
    parse_boxes_.emplace_back(cv::Rect(min_x, min_y, max_x - min_x, max_y - min_y));
    parse_confidences_.emplace_back(score);
    parse_keypoints_.emplace_back(keypoints);
  }

  return finalize(bgr_img, frame_count, out_debug_img);
}

std::list<Armor> YOLOV5::parse_fp16(
  double scale, const uint16_t * output, int rows, int cols, const cv::Mat & bgr_img,
  int frame_count, cv::Mat * out_debug_img)
{
  // 与 parse() 逻辑一致，区别只是逐元素从 fp16 读
  parse_color_ids_.clear();
  parse_num_ids_.clear();
  parse_confidences_.clear();
  parse_boxes_.clear();
  parse_keypoints_.clear();

  const float score_logit_threshold =
    static_cast<float>(std::log(score_threshold_ / (1.0 - score_threshold_)));

  for (int r = 0; r < rows; ++r) {
    const uint16_t * row = output + static_cast<size_t>(r) * static_cast<size_t>(cols);
    const float raw_score = fp16_to_fp32(row[8]);
    if (raw_score < score_logit_threshold) continue;

    const float score = static_cast<float>(sigmoid(raw_score));

    int color_id = 0;
    float color_max = fp16_to_fp32(row[9]);
    for (int i = 1; i < 4; ++i) {
      const float color_score = fp16_to_fp32(row[9 + i]);
      if (color_score > color_max) {
        color_max = color_score;
        color_id = i;
      }
    }

    int class_id = 0;
    float class_max = fp16_to_fp32(row[13]);
    for (int i = 1; i < 9; ++i) {
      const float class_score = fp16_to_fp32(row[13 + i]);
      if (class_score > class_max) {
        class_max = class_score;
        class_id = i;
      }
    }

    std::array<cv::Point2f, 4> keypoints{
      cv::Point2f(fp16_to_fp32(row[0]) / scale, fp16_to_fp32(row[1]) / scale),
      cv::Point2f(fp16_to_fp32(row[6]) / scale, fp16_to_fp32(row[7]) / scale),
      cv::Point2f(fp16_to_fp32(row[4]) / scale, fp16_to_fp32(row[5]) / scale),
      cv::Point2f(fp16_to_fp32(row[2]) / scale, fp16_to_fp32(row[3]) / scale)};

    float min_x = keypoints[0].x;
    float max_x = keypoints[0].x;
    float min_y = keypoints[0].y;
    float max_y = keypoints[0].y;
    for (size_t i = 1; i < keypoints.size(); ++i) {
      min_x = std::min(min_x, keypoints[i].x);
      max_x = std::max(max_x, keypoints[i].x);
      min_y = std::min(min_y, keypoints[i].y);
      max_y = std::max(max_y, keypoints[i].y);
    }

    parse_color_ids_.emplace_back(color_id);
    parse_num_ids_.emplace_back(class_id);
    parse_boxes_.emplace_back(cv::Rect(min_x, min_y, max_x - min_x, max_y - min_y));
    parse_confidences_.emplace_back(score);
    parse_keypoints_.emplace_back(keypoints);
  }

  return finalize(bgr_img, frame_count, out_debug_img);
}

std::list<Armor> YOLOV5::finalize(
  const cv::Mat & bgr_img, int frame_count, cv::Mat * out_debug_img)
{
  std::vector<int> indices;
  cv::dnn::NMSBoxes(parse_boxes_, parse_confidences_, score_threshold_, nms_threshold_, indices);

  std::list<Armor> armors;
  for (const auto & i : indices) {
    std::vector<cv::Point2f> key_points{
      parse_keypoints_[i][0], parse_keypoints_[i][1], parse_keypoints_[i][2],
      parse_keypoints_[i][3]};
    if (use_roi_) {
      armors.emplace_back(
        parse_color_ids_[i], parse_num_ids_[i], parse_confidences_[i], parse_boxes_[i], key_points,
        offset_);
    } else {
      armors.emplace_back(
        parse_color_ids_[i], parse_num_ids_[i], parse_confidences_[i], parse_boxes_[i], key_points);
    }
  }

  tmp_img_ = bgr_img;
  for (auto it = armors.begin(); it != armors.end();) {
    if (!check_name(*it)) {
      it = armors.erase(it);
      continue;
    }

    if (!check_type(*it)) {
      it = armors.erase(it);
      continue;
    }

    // 使用传统方法二次矫正角点
    if (use_traditional_) detector_.detect(*it, bgr_img);

    it->center_norm = get_center_norm(bgr_img, it->center);
    ++it;
  }

  if (debug_) draw_detections(bgr_img, armors, frame_count, out_debug_img);

  return armors;
}

bool YOLOV5::check_name(const Armor & armor) const
{
  auto name_ok = armor.name != ArmorName::not_armor;
  auto confidence_ok = armor.confidence > min_confidence_;

  // 保存不确定的图案，用于神经网络的迭代
  // if (name_ok && !confidence_ok) save(armor);

  return name_ok && confidence_ok;
}

bool YOLOV5::check_type(const Armor & armor) const
{
  auto name_ok = (armor.type == ArmorType::small)
                   ? (armor.name != ArmorName::one && armor.name != ArmorName::base)
                   : (armor.name != ArmorName::two && armor.name != ArmorName::sentry &&
                      armor.name != ArmorName::outpost);

  // 保存异常的图案，用于神经网络的迭代
  // if (!name_ok) save(armor);

  return name_ok;
}

cv::Point2f YOLOV5::get_center_norm(const cv::Mat & bgr_img, const cv::Point2f & center) const
{
  auto h = bgr_img.rows;
  auto w = bgr_img.cols;
  return {center.x / w, center.y / h};
}

void YOLOV5::draw_detections(
  const cv::Mat & img, const std::list<Armor> & armors, int frame_count, cv::Mat * out_debug_img) const
{
  auto detection = img.clone();
  tools::draw_text(detection, fmt::format("[{}]", frame_count), {10, 30}, {255, 0, 0});
  for (const auto & armor : armors) {
    auto info = fmt::format(
      "{:.2f} {} {} {}", armor.confidence, COLORS[armor.color], ARMOR_NAMES[armor.name],
      ARMOR_TYPES[armor.type]);
    tools::draw_points(detection, armor.points, {0, 255, 0});
    tools::draw_text(detection, info, armor.center, {0, 255, 0});
  }

  if (use_roi_) {
    cv::Scalar green(0, 255, 0);
    cv::rectangle(detection, roi_, green, 2);
  }

  if (out_debug_img) {
    *out_debug_img = detection.clone();
  } else {
    cv::resize(detection, detection, {}, 0.5, 0.5);  // 显示时缩小图片尺寸
    cv::imshow("detection", detection);
  }
}

void YOLOV5::save(const Armor & armor) const
{
  auto file_name = fmt::format("{:%Y-%m-%d_%H-%M-%S}", std::chrono::system_clock::now());
  auto img_path = fmt::format("{}/{}_{}.jpg", save_path_, armor.name, file_name);
  cv::imwrite(img_path, tmp_img_);
}

double YOLOV5::sigmoid(double x)
{
  if (x > 0)
    return 1.0 / (1.0 + exp(-x));
  else
    return exp(x) / (1.0 + exp(x));
}

std::list<Armor> YOLOV5::postprocess(
  double scale, cv::Mat & output, const cv::Mat & bgr_img, int frame_count)
{
  return parse(scale, output, bgr_img, frame_count);
}

}  // namespace auto_aim
