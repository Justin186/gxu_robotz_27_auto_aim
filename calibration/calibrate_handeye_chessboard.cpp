#include <fmt/core.h>
#include <yaml-cpp/yaml.h>

#include <Eigen/Dense>  // 必须在opencv2/core/eigen.hpp上面
#include <algorithm>
#include <fstream>
#include <opencv2/core/eigen.hpp>
#include <opencv2/opencv.hpp>

#include "tools/img_tools.hpp"
#include "tools/math_tools.hpp"

const std::string keys =
  "{help h usage ? |                          | 输出命令行参数说明}"
  "{config-path c  | configs/calibration.yaml | yaml配置文件路径 }"
  "{@input-folder  | assets/img_with_q        | 输入文件夹路径   }";

std::vector<cv::Point3f> centers_3d(const cv::Size & pattern_size, const float center_distance)
{
  std::vector<cv::Point3f> centers_3d;

  for (int i = 0; i < pattern_size.height; i++)
    for (int j = 0; j < pattern_size.width; j++)
      centers_3d.push_back({j * center_distance, i * center_distance, 0});

  return centers_3d;
}

Eigen::Quaterniond read_q(const std::string & q_path)
{
  std::ifstream q_file(q_path);
  double w, x, y, z;
  q_file >> w >> x >> y >> z;
  return {w, x, y, z};
}

void load(
  const std::string & input_folder, const std::string & config_path,
  std::vector<double> & R_gimbal2imubody_data, std::vector<cv::Mat> & R_gimbal2world_list,
  std::vector<cv::Mat> & t_gimbal2world_list, std::vector<cv::Mat> & rvecs,
  std::vector<cv::Mat> & tvecs, std::vector<Eigen::Matrix3d> & R_imubody2imuabs_list)
{
  // 读取yaml参数
  auto yaml = YAML::LoadFile(config_path);
  auto pattern_cols = yaml["pattern_cols"].as<int>();
  auto pattern_rows = yaml["pattern_rows"].as<int>();
  auto center_distance_mm = yaml["center_distance_mm"].as<double>();
  R_gimbal2imubody_data = yaml["R_gimbal2imubody"].as<std::vector<double>>();
  auto camera_matrix_data = yaml["camera_matrix"].as<std::vector<double>>();
  auto distort_coeffs_data = yaml["distort_coeffs"].as<std::vector<double>>();

  cv::Size pattern_size(pattern_cols, pattern_rows);
  Eigen::Matrix<double, 3, 3, Eigen::RowMajor> R_gimbal2imubody(R_gimbal2imubody_data.data());
  cv::Matx33d camera_matrix(camera_matrix_data.data());
  cv::Mat distort_coeffs(distort_coeffs_data);

  for (int i = 1; true; i++) {
    // 读取图片和对应四元数
    auto img_path = fmt::format("{}/{}.jpg", input_folder, i);
    auto q_path = fmt::format("{}/{}.txt", input_folder, i);
    auto img = cv::imread(img_path);
    Eigen::Quaterniond q = read_q(q_path);
    if (img.empty()) break;

    // 计算云台的欧拉角
    // 均认为imuabs、imubody、gimbal在同一点（yaw与pitch旋转轴的交点），并且坐标系都认为是前左上
    // camera与标定版坐标系都是右下前
    Eigen::Matrix3d R_imubody2imuabs = q.toRotationMatrix(); // IMU机体坐标系到绝对IMU世界坐标系
    Eigen::Matrix3d R_gimbal2world = R_imubody2imuabs * R_gimbal2imubody;
    Eigen::Vector3d ypr = tools::eulers(R_gimbal2world, 2, 1, 0) * 57.3;  // degree

    // 在图片上显示云台的欧拉角，用来检验R_gimbal2imubody是否正确
    auto drawing = img.clone();
    tools::draw_text(drawing, fmt::format("yaw   {:.2f}", ypr[0]), {40, 40}, {0, 0, 255});
    tools::draw_text(drawing, fmt::format("pitch {:.2f}", ypr[1]), {40, 80}, {0, 0, 255});
    tools::draw_text(drawing, fmt::format("roll  {:.2f}", ypr[2]), {40, 120}, {0, 0, 255});

    // 识别标定板（棋盘格）
    std::vector<cv::Point2f> centers_2d;
    cv::Mat gray;
    cv::cvtColor(img, gray, cv::COLOR_BGR2GRAY);
    auto success = cv::findChessboardCorners(
      gray, pattern_size, centers_2d,
      cv::CALIB_CB_ADAPTIVE_THRESH | cv::CALIB_CB_NORMALIZE_IMAGE);

    if (success) {
      // 亚像素精确化
      cv::cornerSubPix(
        gray, centers_2d, cv::Size(11, 11), cv::Size(-1, -1),
        cv::TermCriteria(cv::TermCriteria::EPS + cv::TermCriteria::COUNT, 30, 0.001));
    }

    // 显示识别结果
    cv::drawChessboardCorners(drawing, pattern_size, centers_2d, success);
    cv::resize(drawing, drawing, {}, 0.5, 0.5);  // 显示时缩小图片尺寸
    cv::imshow("Press any to continue", drawing);
    cv::waitKey(0);

    // 输出识别结果
    fmt::print("[{}] {}\n", success ? "success" : "failure", img_path);
    if (!success) continue;

    // 计算所需的数据
    cv::Mat t_gimbal2world = (cv::Mat_<double>(3, 1) << 0, 0, 0);
    cv::Mat R_gimbal2world_cv;
    cv::eigen2cv(R_gimbal2world, R_gimbal2world_cv);
    cv::Mat rvec, tvec;
    auto centers_3d_ = centers_3d(pattern_size, center_distance_mm);
    cv::solvePnP(
      centers_3d_, centers_2d, camera_matrix, distort_coeffs, rvec, tvec, false, cv::SOLVEPNP_IPPE);

    // 记录所需的数据
    R_gimbal2world_list.emplace_back(R_gimbal2world_cv);
    t_gimbal2world_list.emplace_back(t_gimbal2world);
    rvecs.emplace_back(rvec);
    tvecs.emplace_back(tvec);
    R_imubody2imuabs_list.emplace_back(R_imubody2imuabs);
  }
}

// 从姿态四元数直接识别 IMU 相对云台 yaw/pitch 轴的安装倾斜
// 理想云台的姿态满足 R_gimbal2world = Rz(yaw) * Ry(pitch)，此时世界竖直方向在 imu body 系中的坐标
// a_i = R_imubody2imuabs_i^T * e_z 全部落在同一个平面内，该平面法线即 K * e_y（K = R_gimbal2imubody，
// 为云台 pitch 轴在 imu body 系中的方向）。拟合出法线即可得到安装倾斜，无需相机标定。
void print_imu_mount_tilt(const std::vector<Eigen::Matrix3d> & R_imubody2imuabs_list)
{
  fmt::print("\n=== 从四元数识别 IMU 相对云台轴的安装倾斜 ===\n");
  if (R_imubody2imuabs_list.size() < 3) {
    fmt::print("有效样本不足（{} 个），跳过识别\n", R_imubody2imuabs_list.size());
    return;
  }

  // 每行是一个样本中世界竖直方向在 imu body 系中的坐标
  Eigen::MatrixXd up_in_body(R_imubody2imuabs_list.size(), 3);
  for (size_t i = 0; i < R_imubody2imuabs_list.size(); i++) {
    up_in_body.row(i) =
      (R_imubody2imuabs_list[i].transpose() * Eigen::Vector3d::UnitZ()).transpose();
  }

  // 最小奇异值对应的右奇异向量即平面法线（pitch 轴在 imu body 系中的方向）
  Eigen::JacobiSVD<Eigen::MatrixXd> svd(up_in_body, Eigen::ComputeFullV);
  Eigen::Vector3d pitch_axis = svd.matrixV().col(2);
  if (pitch_axis.y() < 0) pitch_axis = -pitch_axis;

  // 平面拟合残差 = 云台 roll 的散布，用来判断“只有 yaw/pitch”的模型是否成立
  double residual = 0;
  for (int i = 0; i < up_in_body.rows(); i++) {
    double s = up_in_body.row(i).dot(pitch_axis);
    residual += s * s;
  }
  residual = std::sqrt(residual / up_in_body.rows()) * 57.3;  // degree

  const double total = std::acos(std::clamp(pitch_axis.y(), -1.0, 1.0)) * 57.3;
  const double yaw_tilt = std::atan2(-pitch_axis.x(), pitch_axis.y()) * 57.3;
  const double roll_tilt = std::atan2(pitch_axis.z(), pitch_axis.y()) * 57.3;

  fmt::print("平面拟合残差（云台 roll 散布）: {:.3f} degree\n", residual);
  fmt::print(
    "云台 pitch 轴在 imu body 系中的方向 (K*e_y): [{:.4f}, {:.4f}, {:.4f}]\n", pitch_axis.x(),
    pitch_axis.y(), pitch_axis.z());
  fmt::print(
    "与理想 e_y 的夹角: {:.2f} degree  (绕 z/偏航 {:.2f}, 绕 x/滚转 {:.2f})\n", total, yaw_tilt,
    roll_tilt);
  fmt::print(
    "若电控以 IMU x 轴作为枪管轴: 枪管横向偏 {:.2f} degree, yaw 指令需补偿约 {:.2f} degree\n",
    yaw_tilt, -yaw_tilt);
  fmt::print(
    "（符号以实际打靶为准；枪管仰角相对 IMU x 轴的偏置与 pitch 零点简并，无法仅由四元数辨识）\n");
  fmt::print("（拟合值仅反映本批姿态数据，模型残差过大时说明云台不满足理想两轴模型或数据有问题）\n");

  // 生成可直接填入 yaml 的 R_gimbal2imubody（行主序），只保留偏航倾斜 Rz(yaw_tilt)：
  // - pitch 分量（pitch 零点/枪管仰角）与姿态数据简并，无法由四元数辨识，置 0；
  // - roll 分量也不带：运行时 planner 用 R_gimbal2imubody^T 旋转世界系瞄准方向，roll 分量会带来
  //   随目标方位角变化的 pitch 偏差；真实安装的 roll 倾斜会被 solver 与相机外参严格抵消，不需要带。
  const double yaw_rad = yaw_tilt * CV_PI / 180.0;
  Eigen::Matrix3d K = Eigen::Matrix3d::Identity();
  if (std::abs(yaw_rad) > 1e-12) {
    K = Eigen::AngleAxisd(yaw_rad, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  }
  fmt::print(
    "\n对应 R_gimbal2imubody（行主序，仅保留偏航倾斜 {:.2f} degree，roll/pitch 置 0）:\n", yaw_tilt);
  fmt::print(
    "R_gimbal2imubody: [{:.18f}, {:.18f}, {:.18f}, {:.18f}, {:.18f}, {:.18f}, {:.18f}, {:.18f}, "
    "{:.18f}]\n",
    K(0, 0), K(0, 1), K(0, 2), K(1, 0), K(1, 1), K(1, 2), K(2, 0), K(2, 1), K(2, 2));
  fmt::print(
    "（填入 yaml 后需用同一个 R_gimbal2imubody 重跑本程序；仰角/roll 补偿仍由 pitch_offset 或 "
    "calc_gimbal2imubody 另行处理）\n");
}

void print_yaml(
  const std::vector<double> & R_gimbal2imubody_data, const cv::Mat & R_camera2gimbal,
  const cv::Mat & t_camera2gimbal, const Eigen::Vector3d & ypr)
{
  YAML::Emitter result;
  std::vector<double> R_camera2gimbal_data(
    R_camera2gimbal.begin<double>(), R_camera2gimbal.end<double>());
  std::vector<double> t_camera2gimbal_data(
    t_camera2gimbal.begin<double>(), t_camera2gimbal.end<double>());

  result << YAML::BeginMap;
  result << YAML::Key << "R_gimbal2imubody";
  result << YAML::Value << YAML::Flow << R_gimbal2imubody_data;
  result << YAML::Newline;
  result << YAML::Newline;
  result << YAML::Comment(fmt::format(
    "相机同理想情况的偏角: yaw{:.2f} pitch{:.2f} roll{:.2f} degree", ypr[0], ypr[1], ypr[2]));
  result << YAML::Key << "R_camera2gimbal";
  result << YAML::Value << YAML::Flow << R_camera2gimbal_data;
  result << YAML::Key << "t_camera2gimbal";
  result << YAML::Value << YAML::Flow << t_camera2gimbal_data;
  result << YAML::EndMap;

  fmt::print("\n{}\n", result.c_str());
}

int main(int argc, char * argv[])
{
  // 读取命令行参数
  cv::CommandLineParser cli(argc, argv, keys);
  if (cli.has("help")) {
    cli.printMessage();
    return 0;
  }
  auto input_folder = cli.get<std::string>(0);
  auto config_path = cli.get<std::string>("config-path");

  // 从输入文件夹中加载标定所需的数据
  std::vector<double> R_gimbal2imubody_data;
  std::vector<cv::Mat> R_gimbal2world_list, t_gimbal2world_list;
  std::vector<cv::Mat> rvecs, tvecs;
  std::vector<Eigen::Matrix3d> R_imubody2imuabs_list;
  load(
    input_folder, config_path, R_gimbal2imubody_data, R_gimbal2world_list, t_gimbal2world_list,
    rvecs, tvecs, R_imubody2imuabs_list);

  // 手眼标定（用 PARK 替代默认的 TSAI，旋转解在噪声下更稳）
  cv::Mat R_camera2gimbal, t_camera2gimbal;
  cv::calibrateHandEye(
    R_gimbal2world_list, t_gimbal2world_list, rvecs, tvecs, R_camera2gimbal, t_camera2gimbal,
    cv::CALIB_HAND_EYE_PARK);
  t_camera2gimbal /= 1e3;  // mm to m

  // 计算相机同理想情况的偏角
  Eigen::Matrix3d R_camera2gimbal_eigen;
  cv::cv2eigen(R_camera2gimbal, R_camera2gimbal_eigen);
  Eigen::Matrix3d R_gimbal2ideal{{0, -1, 0}, {0, 0, -1}, {1, 0, 0}};
  Eigen::Matrix3d R_camera2ideal = R_gimbal2ideal * R_camera2gimbal_eigen;
  Eigen::Vector3d ypr = tools::eulers(R_camera2ideal, 1, 0, 2) * 57.3;  // degree

  // 输出yaml
  print_yaml(R_gimbal2imubody_data, R_camera2gimbal, t_camera2gimbal, ypr);

  // 从四元数直接识别 IMU 相对云台轴的安装倾斜
  print_imu_mount_tilt(R_imubody2imuabs_list);
}
