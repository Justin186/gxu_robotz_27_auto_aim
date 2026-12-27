#include "hikrobot.hpp"

#include <libusb-1.0/libusb.h>

#include "tools/exiter.hpp"
#include "tools/logger.hpp"

using namespace std::chrono_literals;

namespace io
{
HikRobot::HikRobot(double exposure_ms, double gain, const std::string & vid_pid, bool need_rotation)
: exposure_us_(exposure_ms * 1e3), gain_(gain_), queue_(1), vid_(-1), pid_(-1),
  need_rotation_(need_rotation)
{
  set_vid_pid(vid_pid);
  if (libusb_init(NULL)) tools::logger()->warn("Unable to init libusb!");

  daemon_thread_ = std::thread{[this] {
    tools::logger()->info("HikRobot's daemon thread started.");

    capture_start();

    while (!daemon_quit_) {
      std::this_thread::sleep_for(100ms);
      if (daemon_quit_) break;

      if (capturing_) continue;

      capture_stop();
      // 退出过程中不再尝试重连，避免析构卡在 USB 复位上
      if (daemon_quit_) break;

      reset_usb();
      if (daemon_quit_) break;

      capture_start();
    }

    capture_stop();

    tools::logger()->info("HikRobot's daemon thread stopped.");
  }};
}

HikRobot::~HikRobot()
{
  daemon_quit_ = true;
  if (daemon_thread_.joinable()) daemon_thread_.join();
  tools::logger()->info("HikRobot destructed.");
}

bool HikRobot::read(cv::Mat & img, std::chrono::steady_clock::time_point & timestamp)
{
  CameraData data;
  // 相机掉线时采集线程会退出，队列不再有新数据。
  // 这里必须用带超时的等待，否则主线程会永久阻塞在条件变量上，Ctrl+C 无法退出。
  while (!queue_.pop(data, 100ms)) {
    if (tools::exit_requested() || daemon_quit_) {
      tools::logger()->info("[HikRobot] 收到退出请求，停止等待图像");
      return false;
    }
  }

  img = data.img;
  timestamp = data.timestamp;
  return true;
}

void HikRobot::capture_start()
{
  capturing_ = false;
  capture_quit_ = false;

  unsigned int ret;

  MV_CC_DEVICE_INFO_LIST device_list;
  ret = MV_CC_EnumDevices(MV_USB_DEVICE, &device_list);
  if (ret != MV_OK) {
    tools::logger()->warn("MV_CC_EnumDevices failed: {:#x}", ret);
    return;
  }

  if (device_list.nDeviceNum == 0) {
    tools::logger()->warn("Not found camera!");
    return;
  }

  ret = MV_CC_CreateHandle(&handle_, device_list.pDeviceInfo[0]);
  if (ret != MV_OK) {
    tools::logger()->warn("MV_CC_CreateHandle failed: {:#x}", ret);
    handle_ = nullptr;
    return;
  }

  ret = MV_CC_OpenDevice(handle_);
  if (ret != MV_OK) {
    tools::logger()->warn("MV_CC_OpenDevice failed: {:#x}", ret);
    // 失败也必须释放句柄，否则下次 CreateHandle 会因句柄泄漏而失败
    MV_CC_DestroyHandle(handle_);
    handle_ = nullptr;
    return;
  }

  set_enum_value("BalanceWhiteAuto", MV_BALANCEWHITE_AUTO_CONTINUOUS);
  set_enum_value("ExposureAuto", MV_EXPOSURE_AUTO_MODE_OFF);
  set_enum_value("GainAuto", MV_GAIN_MODE_OFF);
  // ReverseX/ReverseY 会持久化保存在相机端，必须显式写入 false，避免沿用上一次运行的状态
  set_bool_value("ReverseX", need_rotation_);
  set_bool_value("ReverseY", need_rotation_);
  set_float_value("ExposureTime", exposure_us_);
  set_float_value("Gain", gain_);
  MV_CC_SetFrameRate(handle_, 150);

  ret = MV_CC_StartGrabbing(handle_);
  if (ret != MV_OK) {
    tools::logger()->warn("MV_CC_StartGrabbing failed: {:#x}", ret);
    MV_CC_CloseDevice(handle_);
    MV_CC_DestroyHandle(handle_);
    handle_ = nullptr;
    return;
  }

  // 在启动采集线程前置位，避免守护线程把“已开始采集”误判为掉线而反复重连
  capturing_ = true;

  capture_thread_ = std::thread{[this] {
    tools::logger()->info("HikRobot's capture thread started.");

    MV_FRAME_OUT raw;
    MV_CC_PIXEL_CONVERT_PARAM cvt_param;

    // 单次取图超时/丢帧不立即放弃，连续失败达到阈值才判定相机掉线
    constexpr int kMaxConsecutiveFailures = 10;
    int failures = 0;
    int conv_failures = 0;

    while (!capture_quit_) {
      std::this_thread::sleep_for(1ms);

      unsigned int ret;
      unsigned int nMsec = 100;

      ret = MV_CC_GetImageBuffer(handle_, &raw, nMsec);
      if (ret != MV_OK) {
        if (++failures >= kMaxConsecutiveFailures) {
          tools::logger()->warn(
            "MV_CC_GetImageBuffer failed: {:#x} (连续 {} 次)", ret, failures);
          break;
        }
        continue;
      }
      failures = 0;

      auto timestamp = std::chrono::steady_clock::now();
      cv::Mat dst_image;
      bool converted = true;

      // 像素格式不在映射表里时 type_map.at 会抛 std::out_of_range，cvtColor 也可能抛。
      // 采集线程里未捕获的异常会直接 std::terminate 掉整个进程，SDK 句柄来不及释放、
      // 相机被一直占用（下次启动打不开），所以必须在这里兜住：丢弃该帧并限流打印。
      try {
        cv::Mat img(cv::Size(raw.stFrameInfo.nWidth, raw.stFrameInfo.nHeight), CV_8U, raw.pBufAddr);

        cvt_param.nWidth = raw.stFrameInfo.nWidth;
        cvt_param.nHeight = raw.stFrameInfo.nHeight;

        cvt_param.pSrcData = raw.pBufAddr;
        cvt_param.nSrcDataLen = raw.stFrameInfo.nFrameLen;
        cvt_param.enSrcPixelType = raw.stFrameInfo.enPixelType;

        cvt_param.pDstBuffer = img.data;
        cvt_param.nDstBufferSize = img.total() * img.elemSize();
        cvt_param.enDstPixelType = PixelType_Gvsp_BGR8_Packed;

        // ret = MV_CC_ConvertPixelType(handle_, &cvt_param);
        const auto & frame_info = raw.stFrameInfo;
        auto pixel_type = frame_info.enPixelType;
        const static std::unordered_map<MvGvspPixelType, cv::ColorConversionCodes> type_map = {
          {PixelType_Gvsp_BayerGR8, cv::COLOR_BayerGR2RGB},
          {PixelType_Gvsp_BayerRG8, cv::COLOR_BayerRG2RGB},
          {PixelType_Gvsp_BayerGB8, cv::COLOR_BayerGB2RGB},
          {PixelType_Gvsp_BayerBG8, cv::COLOR_BayerBG2RGB}};
        if (pixel_type == PixelType_Gvsp_RGB8_Packed) {
          // 将img重新解释为三通道图像
          img = cv::Mat(frame_info.nHeight, frame_info.nWidth, CV_8UC3, raw.pBufAddr);
          cv::cvtColor(img, dst_image, cv::COLOR_RGB2BGR);
        }
        // else if (type_map.find(pixel_type) == type_map.end()) {
        //   tools::logger()->warn("Unsupported pixel type: {:#x}", pixel_type);
        //   break;
        // }
        else {
          cv::cvtColor(img, dst_image, type_map.at(pixel_type));
        }
        queue_.push({dst_image, timestamp});
      } catch (const std::exception & e) {
        converted = false;
        // 只在连续失败的第一帧打印，避免 150fps 刷屏
        if (conv_failures++ == 0)
          tools::logger()->warn(
            "HikRobot 图像转换异常，丢弃该帧: {} (像素格式 {:#x})", e.what(),
            raw.stFrameInfo.enPixelType);
      }
      if (converted) conv_failures = 0;

      ret = MV_CC_FreeImageBuffer(handle_, &raw);
      if (ret != MV_OK) {
        tools::logger()->warn("MV_CC_FreeImageBuffer failed: {:#x}", ret);
        break;
      }
    }

    capturing_ = false;
    tools::logger()->info("HikRobot's capture thread stopped.");
  }};
}

void HikRobot::capture_stop()
{
  capture_quit_ = true;
  if (capture_thread_.joinable()) capture_thread_.join();

  if (handle_ == nullptr) return;

  // 每一步都必须尝试执行：任一步失败就 return 会跳过后面的 CloseDevice/DestroyHandle，
  // 造成句柄泄漏、相机被一直占用，之后既连不上，进程也无法干净退出
  unsigned int ret;

  ret = MV_CC_StopGrabbing(handle_);
  if (ret != MV_OK) tools::logger()->warn("MV_CC_StopGrabbing failed: {:#x}", ret);

  ret = MV_CC_CloseDevice(handle_);
  if (ret != MV_OK) tools::logger()->warn("MV_CC_CloseDevice failed: {:#x}", ret);

  ret = MV_CC_DestroyHandle(handle_);
  if (ret != MV_OK) tools::logger()->warn("MV_CC_DestroyHandle failed: {:#x}", ret);

  handle_ = nullptr;
}

void HikRobot::set_float_value(const std::string & name, double value)
{
  unsigned int ret;

  ret = MV_CC_SetFloatValue(handle_, name.c_str(), value);

  if (ret != MV_OK) {
    tools::logger()->warn("MV_CC_SetFloatValue(\"{}\", {}) failed: {:#x}", name, value, ret);
    return;
  }
}

void HikRobot::set_enum_value(const std::string & name, unsigned int value)
{
  unsigned int ret;

  ret = MV_CC_SetEnumValue(handle_, name.c_str(), value);

  if (ret != MV_OK) {
    tools::logger()->warn("MV_CC_SetEnumValue(\"{}\", {}) failed: {:#x}", name, value, ret);
    return;
  }
}

void HikRobot::set_bool_value(const std::string & name, bool value)
{
  unsigned int ret;

  ret = MV_CC_SetBoolValue(handle_, name.c_str(), value);

  if (ret != MV_OK) {
    tools::logger()->warn("MV_CC_SetBoolValue(\"{}\", {}) failed: {:#x}", name, value, ret);
    return;
  }
}

void HikRobot::set_vid_pid(const std::string & vid_pid)
{
  auto index = vid_pid.find(':');
  if (index == std::string::npos) {
    tools::logger()->warn("Invalid vid_pid: \"{}\"", vid_pid);
    return;
  }

  auto vid_str = vid_pid.substr(0, index);
  auto pid_str = vid_pid.substr(index + 1);

  try {
    vid_ = std::stoi(vid_str, 0, 16);
    pid_ = std::stoi(pid_str, 0, 16);
  } catch (const std::exception &) {
    tools::logger()->warn("Invalid vid_pid: \"{}\"", vid_pid);
  }
}

void HikRobot::reset_usb() const
{
  if (vid_ == -1 || pid_ == -1) return;

  // https://github.com/ralight/usb-reset/blob/master/usb-reset.c
  auto handle = libusb_open_device_with_vid_pid(NULL, vid_, pid_);
  if (!handle) {
    tools::logger()->warn("Unable to open usb!");
    return;
  }

  if (libusb_reset_device(handle))
    tools::logger()->warn("Unable to reset usb!");
  else
    tools::logger()->info("Reset usb successfully :)");

  libusb_close(handle);
}

}  // namespace io