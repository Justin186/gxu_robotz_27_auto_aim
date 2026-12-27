#include "recorder.hpp"

#include <fmt/chrono.h>

#include <filesystem>
#include <iostream>
#include <sstream>
#include <string>

#include "math_tools.hpp"
#include "tools/logger.hpp"

namespace tools
{
Recorder::Recorder(double fps, double min_free_memory_ratio)
: init_(false),
  stop_thread_(false),
  stopped_(false),
  fps_(fps),
  min_free_memory_ratio_(min_free_memory_ratio),
  queue_(1, [this] {
    if (!stopped_) ++dropped_frames_;
  })
{
  start_time_ = std::chrono::steady_clock::now();
  last_time_ = start_time_;
  last_mem_check_ = start_time_;

  auto folder_path = "records";
  auto file_name = fmt::format("{:%Y-%m-%d_%H-%M-%S}", std::chrono::system_clock::now());
  text_path_ = fmt::format("{}/{}.txt", folder_path, file_name);
  video_path_ = fmt::format("{}/{}.avi", folder_path, file_name);
}

Recorder::~Recorder()
{
  stop();
}

void Recorder::stop()
{
  if (stopped_) return;
  stopped_ = true;
  stop_thread_ = true;
  // 退出时给队列中额外推入一个空帧，避免 pop 一直等待
  queue_.push({cv::Mat::zeros(0, 0, 0), {0, 0, 0, 0}, std::chrono::steady_clock::now()});
  if (saving_thread_.joinable()) saving_thread_.join();  // 等待视频保存线程结束

  if (!init_) return;
  if (dropped_frames_ > 0) {
    std::cerr << "[Recorder] 写盘队列已满，累计丢弃 " << dropped_frames_ << " 帧\n";
  }
  text_writer_.close();
  video_writer_.release();
}

void Recorder::save_to_file()
{
  while (!stop_thread_) {
    FrameData frame;
    queue_.pop(frame);  // 从队列中取出帧数据
    if (frame.img.empty()) {
      tools::logger()->debug("Recorder received empty img. Skip this frame.");
      continue;
    }
    // 写入视频文件
    video_writer_.write(frame.img);

    // 写入文本文件（输出顺序为wxyz）
    Eigen::Vector4d xyzw = frame.q.coeffs();
    auto since_begin = tools::delta_time(frame.timestamp, start_time_);
    text_writer_ << fmt::format(
      "{} {} {} {} {}\n", since_begin, xyzw[3], xyzw[0], xyzw[1], xyzw[2]);
  }
}

double Recorder::available_memory_ratio()
{
  std::ifstream meminfo("/proc/meminfo");
  if (!meminfo.is_open()) return 100.0;  // 读取失败视为内存充足，避免误停

  long mem_total_kb = 0, mem_available_kb = 0;
  std::string line;
  while (std::getline(meminfo, line)) {
    if (line.rfind("MemTotal:", 0) == 0) {
      std::istringstream iss(line.substr(9));
      iss >> mem_total_kb;
    } else if (line.rfind("MemAvailable:", 0) == 0) {
      std::istringstream iss(line.substr(13));
      iss >> mem_available_kb;
      break;
    }
  }
  if (mem_total_kb <= 0 || mem_available_kb <= 0) return 100.0;
  return 100.0 * static_cast<double>(mem_available_kb) / static_cast<double>(mem_total_kb);
}

void Recorder::check_memory()
{
  if (min_free_memory_ratio_ <= 0.0) return;  // 未启用内存防护

  auto now = std::chrono::steady_clock::now();
  if (tools::delta_time(now, last_mem_check_) < 1.0) return;  // 每秒检查一次
  last_mem_check_ = now;

  double ratio = available_memory_ratio();
  if (ratio < min_free_memory_ratio_) {
    tools::logger()->warn(
      "[Recorder] 可用内存 {:.1f}% 低于阈值 {:.1f}%，停止录包", ratio, min_free_memory_ratio_);
    stop();
  }
}

void Recorder::record(
  const cv::Mat & img, const Eigen::Quaterniond & q,
  const std::chrono::steady_clock::time_point & timestamp)
{
  if (stopped_ || img.empty()) return;
  check_memory();
  if (stopped_) return;

  auto since_last = tools::delta_time(timestamp, last_time_);
  if (since_last < 1.0 / fps_) return;

  if (!init_) {
    init(img);
    if (!init_) {
      stopped_ = true;
      return;
    }
  }

  last_time_ = timestamp;
  queue_.push({img, q, timestamp});
}

void Recorder::init(const cv::Mat & img)
{
  std::error_code error;
  std::filesystem::create_directory(std::filesystem::path(text_path_).parent_path(), error);
  if (error) {
    std::cerr << "[Recorder] 无法创建录包目录 " << error.message() << '\n';
    return;
  }

  text_writer_.open(text_path_);
  if (!text_writer_.is_open()) {
    std::cerr << "[Recorder] 无法打开录包文件 " << text_path_ << '\n';
    return;
  }

  auto fourcc = cv::VideoWriter::fourcc('M', 'J', 'P', 'G');
  if (!video_writer_.open(video_path_, fourcc, fps_, img.size())) {
    std::cerr << "[Recorder] 无法打开录包文件 " << video_path_ << '\n';
    text_writer_.close();
    return;
  }

  saving_thread_ = std::thread(&Recorder::save_to_file, this);  // 启动保存线程
  init_ = true;
}

}  // namespace tools
