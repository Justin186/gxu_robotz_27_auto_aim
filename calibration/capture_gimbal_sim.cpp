#include <fmt/core.h>

#include <chrono>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <opencv2/opencv.hpp>
#include <thread>

#include "io/shm_ipc/shm_adapter.hpp"
#include "tools/img_tools.hpp"
#include "tools/logger.hpp"
#include "tools/math_tools.hpp"

using namespace std::chrono_literals;

const std::string keys =
  "{help h usage ?  |                     | 输出命令行参数说明}"
  "{output-folder o |  assets/img_with_q  | 输出文件夹路径   }";

void write_q(const std::string q_path, const Eigen::Quaterniond & q)
{
  std::ofstream q_file(q_path);
  Eigen::Vector4d xyzw = q.coeffs();
  // 输出顺序为wxyz
  q_file << fmt::format("{} {} {} {}", xyzw[3], xyzw[0], xyzw[1], xyzw[2]);
  q_file.close();
}

// 返回 false 表示共享内存连不上，调用方按错误处理
bool capture_loop(const std::string & output_folder)
{
  io::ShmAdapter shm;
  if (!shm.is_connected()) {
    tools::logger()->error("连接共享内存失败：请先启动仿真（sim / talos-ipc 发布端）");
    return false;
  }
  shm.print_status();

  cv::Mat img;
  std::chrono::steady_clock::time_point timestamp;
  int count = 0;

  while (true) {
    // consume_next_frame 除了取图，还会把这一轮的 gimbal/odom/muzzle/camera 通道一起消费掉。
    // 新版 sim 是捆绑式同步发布：任一位姿通道残留 dirty，它就不再出下一帧（表现为卡死）。
    if (!shm.consume_next_frame(img, timestamp)) {
      // 空转时也要处理按键，否则仿真没推流时窗口不刷新、按 q 也退不出去
      if (cv::waitKey(1) == 'q') break;
      std::this_thread::sleep_for(1ms);
      continue;
    }

    // 姿态上面已经被消费掉了，这里拿的是适配器缓存的最近一次云台姿态。
    // 注意 timestamp_ns 在降级路径下不会被写，先初始化。
    Eigen::Quaterniond q = Eigen::Quaterniond::Identity();
    uint64_t timestamp_ns = 0;
    if (!shm.read_gimbal_pose(q, timestamp_ns)) continue;

    // 在图像上显示欧拉角，用来判断imuabs系的xyz正方向，同时判断imu是否存在零漂
    auto img_with_ypr = img.clone();
    Eigen::Vector3d zyx = tools::eulers(q, 2, 1, 0) * 57.3;  // degree
    tools::draw_text(img_with_ypr, fmt::format("Z {:.2f}", zyx[0]), {40, 40}, {0, 0, 255});
    tools::draw_text(img_with_ypr, fmt::format("Y {:.2f}", zyx[1]), {40, 80}, {0, 0, 255});
    tools::draw_text(img_with_ypr, fmt::format("X {:.2f}", zyx[2]), {40, 120}, {0, 0, 255});
    tools::draw_text(img_with_ypr, "SIM", {40, 160}, {0, 255, 255});

    std::vector<cv::Point2f> centers_2d;
    auto success = cv::findCirclesGrid(img, cv::Size(10, 7), centers_2d);  // 默认是对称圆点图案
    cv::drawChessboardCorners(img_with_ypr, cv::Size(10, 7), centers_2d, success);  // 显示识别结果
    cv::resize(img_with_ypr, img_with_ypr, {}, 0.5, 0.5);  // 显示时缩小图片尺寸

    // 按"s"保存图片和对应四元数，按"q"退出程序
    cv::imshow("Press s to save, q to quit", img_with_ypr);
    auto key = cv::waitKey(1);
    if (key == 'q')
      break;
    else if (key != 's')
      continue;

    // 保存图片和四元数
    count++;
    auto img_path = fmt::format("{}/{}.jpg", output_folder, count);
    auto q_path = fmt::format("{}/{}.txt", output_folder, count);
    cv::imwrite(img_path, img);
    write_q(q_path, q);
    tools::logger()->info("[{}] Saved in {}", count, output_folder);
  }

  return true;
}

int main(int argc, char * argv[])
{
  // 读取命令行参数
  cv::CommandLineParser cli(argc, argv, keys);
  if (cli.has("help")) {
    cli.printMessage();
    return 0;
  }
  auto output_folder = cli.get<std::string>("output-folder");

  // 新建输出文件夹
  std::filesystem::create_directory(output_folder);

  tools::logger()->info("默认标定板尺寸为10列7行（仿真版：图像与云台姿态均来自共享内存）");
  // 主循环，保存图片和对应四元数
  if (!capture_loop(output_folder)) return 1;

  tools::logger()->warn("注意四元数输出顺序为wxyz");

  return 0;
}
