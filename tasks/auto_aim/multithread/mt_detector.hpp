#ifndef AUTO_AIM__MT_DETECTOR_HPP
#define AUTO_AIM__MT_DETECTOR_HPP

#include <chrono>
#include <future>
#include <memory>
#include <mutex>
#include <opencv2/opencv.hpp>
#include <string>
#include <tuple>
#include <vector>

#include "tasks/auto_aim/infer/backend.hpp"
#include "tasks/auto_aim/yolos/yolov5.hpp"
#include "tools/logger.hpp"
#include "tools/thread_safe_queue.hpp"

namespace auto_aim
{
namespace multithread
{

class MultiThreadDetector
{
public:
  MultiThreadDetector(const std::string & config_path, bool debug = false);

  void push(cv::Mat img, std::chrono::steady_clock::time_point t);

  std::tuple<std::list<Armor>, std::chrono::steady_clock::time_point> pop();  //暂时不支持yolov8

  std::tuple<cv::Mat, std::list<Armor>, std::chrono::steady_clock::time_point> debug_pop();

private:
  // 推理在后台线程完成，结果整块搬进这个结构体，队列里只传 future。
  // 后端的输出视图指向后端内部缓冲，会被下一次推理覆盖，所以必须拷出来。
  struct InferResult
  {
    std::vector<float> data;
    int rows{0};
    int cols{0};
  };
  using InferHandle = std::shared_ptr<std::future<InferResult>>;

  std::unique_ptr<IBackend> backend_;
  // 后端内部只有一个 InferRequest，推理必须串行
  std::mutex infer_mutex_;
  YOLO yolo_;

  tools::ThreadSafeQueue<
    std::tuple<cv::Mat, std::chrono::steady_clock::time_point, InferHandle>>
    queue_{16, [] { tools::logger()->debug("[MultiThreadDetector] queue is full!"); }};
};

}  // namespace multithread

}  // namespace auto_aim

#endif  // AUTO_AIM__MT_DETECTOR_HPP
