#ifndef AUTO_AIM__YOLOV5_HPP
#define AUTO_AIM__YOLOV5_HPP

#include <array>
#include <list>
#include <memory>
#include <opencv2/opencv.hpp>
#include <string>
#include <vector>

#include "tasks/auto_aim/armor.hpp"
#include "tasks/auto_aim/detector.hpp"
#include "tasks/auto_aim/infer/backend.hpp"
#include "tasks/auto_aim/yolo.hpp"

namespace auto_aim
{
class YOLOV5 : public YOLOBase
{
public:
  YOLOV5(
    const std::string & config_path, bool debug, const std::string & device = "", int infer_threads = 0,
    const std::string & model_path = "");

  std::list<Armor> detect(const cv::Mat & bgr_img, int frame_count) override;

  std::list<Armor> detect(const cv::Mat & bgr_img, int frame_count, cv::Mat & out_debug_img) override;

  std::list<Armor> postprocess(
    double scale, cv::Mat & output, const cv::Mat & bgr_img, int frame_count) override;

private:
  std::string model_path_;
  std::string save_path_, debug_path_;
  bool debug_, use_roi_, use_traditional_;

  const int class_num_ = 13;
  const float nms_threshold_ = 0.3;
  const float score_threshold_ = 0.7;
  double min_confidence_, binary_threshold_;

  // 推理后端（x86 = OpenVINO，jetson = TensorRT），由编译期 SP_ARCH 决定
  std::unique_ptr<IBackend> backend_;

  // 640x640 letterbox 缓冲，复用避免每帧分配
  cv::Mat letterbox_buffer_;

  // parse / parse_fp16 复用的容器，避免每帧重新分配
  std::vector<int> parse_color_ids_;
  std::vector<int> parse_num_ids_;
  std::vector<float> parse_confidences_;
  std::vector<cv::Rect> parse_boxes_;
  std::vector<std::array<cv::Point2f, 4>> parse_keypoints_;

  cv::Rect roi_;
  cv::Point2f offset_;
  cv::Mat tmp_img_;

  Detector detector_;
  friend class MultiThreadDetector;

  bool check_name(const Armor & armor) const;
  bool check_type(const Armor & armor) const;

  cv::Point2f get_center_norm(const cv::Mat & bgr_img, const cv::Point2f & center) const;

  // 网络输出 fp32（OpenVINO / TRT fp32 引擎）
  std::list<Armor> parse(
    double scale, cv::Mat & output, const cv::Mat & bgr_img, int frame_count,
    cv::Mat * out_debug_img = nullptr);

  // 网络输出 fp16（TRT fp16 引擎）：省掉整块 fp16->fp32 转换
  std::list<Armor> parse_fp16(
    double scale, const uint16_t * output, int rows, int cols, const cv::Mat & bgr_img,
    int frame_count, cv::Mat * out_debug_img = nullptr);

  // parse 与 parse_fp16 共用的收尾：NMS -> Armor -> 过滤 -> 画图
  std::list<Armor> finalize(
    const cv::Mat & bgr_img, int frame_count, cv::Mat * out_debug_img);

  std::list<Armor> detect_impl(const cv::Mat & raw_img, int frame_count, cv::Mat * out_debug_img);

  void save(const Armor & armor) const;
  void draw_detections(const cv::Mat & img, const std::list<Armor> & armors, int frame_count, cv::Mat * out_debug_img = nullptr) const;
  double sigmoid(double x);
};

}  // namespace auto_aim

#endif  //AUTO_AIM__YOLOV5_HPP
