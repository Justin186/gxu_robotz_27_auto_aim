#include <fmt/core.h>

#include <Eigen/Dense>
#include <cmath>
#include <string>

void print_usage(const char * argv0)
{
  fmt::print("用法: {} yaw pitch roll\n", argv0);
  fmt::print("  绕 imu body 各轴的安装倾斜角，单位: degree（旋转矢量 / Rodrigues 分量）\n");
  fmt::print("  yaw   绕 imu body z 轴（偏航方向）的倾斜\n");
  fmt::print("  pitch 绕 imu body y 轴（仰角零点方向）的倾斜，四元数不可辨识，一般取 0\n");
  fmt::print("  roll  绕 imu body x 轴（滚转方向）的倾斜\n");
  fmt::print("输出可直接填入 yaml 的 R_gimbal2imubody（行主序）\n");
}

int main(int argc, char * argv[])
{
  if (argc == 2 && (std::string(argv[1]) == "--help" || std::string(argv[1]) == "-h")) {
    print_usage(argv[0]);
    return 0;
  }
  if (argc != 4) {
    print_usage(argv[0]);
    return 1;
  }

  const double yaw = std::stod(argv[1]) * M_PI / 180.0;
  const double pitch = std::stod(argv[2]) * M_PI / 180.0;
  const double roll = std::stod(argv[3]) * M_PI / 180.0;

  const Eigen::Vector3d rotvec(roll, pitch, yaw);
  const double angle = rotvec.norm();
  Eigen::Matrix3d K = Eigen::Matrix3d::Identity();
  if (angle > 1e-12) K = Eigen::AngleAxisd(angle, rotvec.normalized()).toRotationMatrix();

  fmt::print(
    "R_gimbal2imubody: [{:.18f}, {:.18f}, {:.18f}, {:.18f}, {:.18f}, {:.18f}, {:.18f}, {:.18f}, "
    "{:.18f}]\n",
    K(0, 0), K(0, 1), K(0, 2), K(1, 0), K(1, 1), K(1, 2), K(2, 0), K(2, 1), K(2, 2));
  return 0;
}
