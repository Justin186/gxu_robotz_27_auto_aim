#ifndef AUTO_AIM__CLASSIFIER_HPP
#define AUTO_AIM__CLASSIFIER_HPP

#include <opencv2/opencv.hpp>
#include <string>

#ifndef SP_INFER_BACKEND_TENSORRT
#include <openvino/openvino.hpp>
#endif

#include "armor.hpp"

namespace auto_aim
{
class Classifier
{
public:
  explicit Classifier(const std::string & config_path);

  void classify(Armor & armor);

  void ovclassify(Armor & armor);

private:
  // 小分类网络（tiny_resnet，输入 32x32）用过 OpenCV DNN。
  // jetson 上不再编译 OpenVINO 那一份，ovclassify() 直接转发给它 ——
  // 这个网络在 CPU 上只要几十微秒，没必要为它单独构建 TensorRT 引擎。
  cv::dnn::Net net_;
#ifndef SP_INFER_BACKEND_TENSORRT
  ov::Core core_;
  ov::CompiledModel compiled_model_;
#endif
};

}  // namespace auto_aim

#endif  // AUTO_AIM__CLASSIFIER_HPP