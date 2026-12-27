#ifndef IO__USBCamera_HPP
#define IO__USBCamera_HPP

#include <atomic>
#include <chrono>
#include <iostream>
#include <opencv2/opencv.hpp>
#include <thread>

#include "tools/thread_safe_queue.hpp"

namespace io
{
class USBCamera
{
public:
  USBCamera(
    const std::string & open_name, const std::string & config_path,
    const std::string & side = "");
  ~USBCamera();
  cv::Mat read();
  // 返回 false 表示已收到退出请求且无法再提供图像
  bool read(cv::Mat & img, std::chrono::steady_clock::time_point & timestamp);
  bool try_read(cv::Mat & img, std::chrono::steady_clock::time_point & timestamp);
  uint64_t capture_count() const { return capture_count_; }
  // 采集线程维护的最新帧，供图传直接读取（与推理解耦，保证实时）
  cv::Mat get_latest_img();
  std::string device_name;

private:
  struct CameraData
  {
    cv::Mat img;
    std::chrono::steady_clock::time_point timestamp;
  };

  std::mutex cap_mutex_;
  std::mutex latest_img_mutex_;
  cv::Mat latest_img_;
  cv::VideoCapture cap_;
  cv::Mat img_;
  std::string open_name_;
  std::string side_;
  int usb_exposure_, usb_frame_rate_, sharpness_;
  int open_count_;
  double image_width_, image_height_;
  int usb_gamma_, usb_gain_;
  // 跨线程读写，必须用原子量，否则编译器可能把循环里的检查提到循环外，导致永远不退出
  std::atomic<bool> quit_{false}, ok_{false};
  std::atomic<uint64_t> capture_count_{0};
  std::thread capture_thread_;
  std::thread daemon_thread_;
  tools::ThreadSafeQueue<CameraData, true> queue_;

  void try_open();
  void open();
  void close();
};

}  // namespace io

#endif