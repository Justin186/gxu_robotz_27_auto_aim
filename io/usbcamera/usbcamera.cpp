#include "usbcamera.hpp"

#include <stdexcept>

#include "tools/exiter.hpp"
#include "tools/logger.hpp"
#include "tools/yaml.hpp"

using namespace std::chrono_literals;

namespace io
{
USBCamera::USBCamera(
  const std::string & open_name, const std::string & config_path, const std::string & side)
: open_name_(open_name), side_(side), queue_(1), open_count_(0)
{
  auto yaml = tools::load(config_path);

  // 侧向相机参数支持左右分开：优先读 {side}_{key}，缺省回退到共享 {key}
  auto read_cam = [&yaml, &side](const std::string & key, double fallback) {
    if (!side.empty() && yaml[side + "_" + key]) return yaml[side + "_" + key].as<double>();
    if (yaml[key]) return yaml[key].as<double>();
    return fallback;
  };

  image_width_ = read_cam("image_width", 1280.0);
  image_height_ = read_cam("image_height", 720.0);
  usb_exposure_ = static_cast<int>(read_cam("usb_exposure", 1.0));
  usb_frame_rate_ = static_cast<int>(read_cam("usb_frame_rate", 60.0));
  usb_gamma_ = static_cast<int>(read_cam("usb_gamma", 16.0));
  usb_gain_ = static_cast<int>(read_cam("usb_gain", 0.0));
  try_open();

  // 守护线程
  daemon_thread_ = std::thread{[this] {
    // tools::logger()->info("daemon thread start");
    while (!quit_ && !tools::exit_requested()) {
      std::this_thread::sleep_for(100ms);

      if (ok_) continue;

      if (open_count_ > 20) {
        tools::logger()->warn("Give up to open {} USB camera", this->device_name);
        quit_ = true;

        {
          std::lock_guard<std::mutex> lock(cap_mutex_);
          close();  // 先关闭摄像头
        }

        if (capture_thread_.joinable()) {
          tools::logger()->warn("Stopping capture thread");
          capture_thread_.join();
        }

        break;
      }

      if (capture_thread_.joinable()) capture_thread_.join();

      {
        std::lock_guard<std::mutex> lock(cap_mutex_);
        close();
      }
      // 析构可能正好发生在下面，此时不要再重连
      if (quit_ || tools::exit_requested()) break;
      try_open();
    }
    // tools::logger()->info("daemon thread exit");
  }};
}

USBCamera::~USBCamera()
{
  quit_ = true;
  {
    std::lock_guard<std::mutex> lock(cap_mutex_);
    close();
  }
  if (daemon_thread_.joinable()) daemon_thread_.join();
  if (capture_thread_.joinable()) capture_thread_.join();
  // 守护线程可能在析构过程中刚完成一次重连（先 close 再 try_open），
  // 这里必须再释放一次，否则设备会被残留句柄占住，下次启动打不开
  {
    std::lock_guard<std::mutex> lock(cap_mutex_);
    close();
  }
  tools::logger()->info("USBCamera destructed.");
}

cv::Mat USBCamera::read()
{
  std::lock_guard<std::mutex> lock(cap_mutex_);
  if (!cap_.isOpened()) {
    tools::logger()->warn("Failed to read {} USB camera", this->device_name);
    return cv::Mat();
  }
  cap_ >> img_;
  return img_;
}

bool USBCamera::read(cv::Mat & img, std::chrono::steady_clock::time_point & timestamp)
{
  CameraData data;
  // 带超时等待，保证相机掉线时 Ctrl+C 仍能退出
  while (!queue_.pop(data, 100ms)) {
    if (tools::exit_requested() || quit_) return false;
  }

  img = data.img;
  timestamp = data.timestamp;
  return true;
}

bool USBCamera::try_read(cv::Mat & img, std::chrono::steady_clock::time_point & timestamp)
{
  if (queue_.empty()) return false;

  CameraData data;
  queue_.pop(data);
  img = data.img;
  timestamp = data.timestamp;
  return true;
}

cv::Mat USBCamera::get_latest_img()
{
  std::lock_guard<std::mutex> lock(latest_img_mutex_);
  return latest_img_.clone();
}

void USBCamera::open()
{
  std::lock_guard<std::mutex> lock(cap_mutex_);
  std::string true_device_name = "/dev/" + open_name_;
  cap_.open(true_device_name, cv::CAP_V4L);
  if (!cap_.isOpened()) {
    tools::logger()->warn("Failed to open USB camera");
    return;
  }
  sharpness_ = cap_.get(cv::CAP_PROP_SHARPNESS);
  tools::logger()->info("{} sharpness: {}", open_name_, sharpness_);
  cap_.set(cv::CAP_PROP_FOURCC, cv::VideoWriter::fourcc('M', 'J', 'P', 'G'));
  cap_.set(cv::CAP_PROP_FPS, usb_frame_rate_);
  cap_.set(cv::CAP_PROP_GAMMA, usb_gamma_);
  cap_.set(cv::CAP_PROP_GAIN, usb_gain_);

  if (sharpness_ == 2) {
    device_name = "left";
  } else if (sharpness_ == 6) {
    device_name = "right";
  }

  cap_.set(cv::CAP_PROP_FRAME_WIDTH, image_width_);
  cap_.set(cv::CAP_PROP_FRAME_HEIGHT, image_height_);
  // 分辨率变更会重置传感器曝光模式，所以手动曝光必须放在分辨率之后重新设置
  cap_.set(cv::CAP_PROP_AUTO_EXPOSURE, 1);  // 1 = 手动曝光
  cap_.set(cv::CAP_PROP_EXPOSURE, usb_exposure_);

  tools::logger()->info("{} USBCamera opened", device_name);
  tools::logger()->info(
    "{} exposure actual: {}", device_name, cap_.get(cv::CAP_PROP_EXPOSURE));
  tools::logger()->info("USBCamera fps:{}", cap_.get(cv::CAP_PROP_FPS));
  // tools::logger()->info("USBCamera gamma:{}", cap_.get(cv::CAP_PROP_GAMMA));

  // 取图线程
  capture_thread_ = std::thread{[this] {
    ok_ = true;
    std::this_thread::sleep_for(50ms);
    tools::logger()->info("[{} USB camera] capture thread started ", this->device_name);
    while (!quit_ && !tools::exit_requested()) {
      std::this_thread::sleep_for(1ms);

      cv::Mat img;
      bool success;
      {
        std::lock_guard<std::mutex> lock(cap_mutex_);
        if (!cap_.isOpened()) {
          break;
        }
        success = cap_.read(img);
      }

      if (!success) {
        tools::logger()->warn("Failed to read frame, exiting capture thread");
        break;
      }

      auto timestamp = std::chrono::steady_clock::now();
      queue_.push({img, timestamp});
      {
        std::lock_guard<std::mutex> lock(latest_img_mutex_);
        latest_img_ = img;
      }
      capture_count_++;
    }
    ok_ = false;
  }};
}

void USBCamera::try_open()
{
  try {
    open();
    open_count_++;
  } catch (const std::exception & e) {
    tools::logger()->warn("{}", e.what());
  }
}

void USBCamera::close()
{
  if (cap_.isOpened()) {
    cap_.release();
    tools::logger()->info("USB camera released.");
  }
}

}  // namespace io