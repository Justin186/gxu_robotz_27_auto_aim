#include "solver.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <vector>

#include "tools/logger.hpp"
#include "tools/math_tools.hpp"

namespace auto_aim
{
constexpr double LIGHTBAR_LENGTH = 56e-3;     // m
constexpr double BIG_ARMOR_WIDTH = 230e-3;    // m
constexpr double SMALL_ARMOR_WIDTH = 135e-3;  // m

const std::vector<cv::Point3f> BIG_ARMOR_POINTS{
  {0, BIG_ARMOR_WIDTH / 2, LIGHTBAR_LENGTH / 2},
  {0, -BIG_ARMOR_WIDTH / 2, LIGHTBAR_LENGTH / 2},
  {0, -BIG_ARMOR_WIDTH / 2, -LIGHTBAR_LENGTH / 2},
  {0, BIG_ARMOR_WIDTH / 2, -LIGHTBAR_LENGTH / 2}};
const std::vector<cv::Point3f> SMALL_ARMOR_POINTS{
  {0, SMALL_ARMOR_WIDTH / 2, LIGHTBAR_LENGTH / 2},
  {0, -SMALL_ARMOR_WIDTH / 2, LIGHTBAR_LENGTH / 2},
  {0, -SMALL_ARMOR_WIDTH / 2, -LIGHTBAR_LENGTH / 2},
  {0, SMALL_ARMOR_WIDTH / 2, -LIGHTBAR_LENGTH / 2}};

Solver::Solver(const std::string & config_path) : R_gimbal2world_(Eigen::Matrix3d::Identity())
{
  auto yaml = YAML::LoadFile(config_path);

  auto R_gimbal2imubody_data = yaml["R_gimbal2imubody"].as<std::vector<double>>();
  auto R_camera2gimbal_data = yaml["R_camera2gimbal"].as<std::vector<double>>();
  auto t_camera2gimbal_data = yaml["t_camera2gimbal"].as<std::vector<double>>();
  R_gimbal2imubody_ = Eigen::Matrix<double, 3, 3, Eigen::RowMajor>(R_gimbal2imubody_data.data());
  R_camera2gimbal_ = Eigen::Matrix<double, 3, 3, Eigen::RowMajor>(R_camera2gimbal_data.data());
  t_camera2gimbal_ = Eigen::Matrix<double, 3, 1>(t_camera2gimbal_data.data());

  auto camera_matrix_data = yaml["camera_matrix"].as<std::vector<double>>();
  auto distort_coeffs_data = yaml["distort_coeffs"].as<std::vector<double>>();
  Eigen::Matrix<double, 3, 3, Eigen::RowMajor> camera_matrix(camera_matrix_data.data());
  Eigen::Matrix<double, 1, 5> distort_coeffs(distort_coeffs_data.data());
  cv::eigen2cv(camera_matrix, camera_matrix_);
  cv::eigen2cv(distort_coeffs, distort_coeffs_);
}

Eigen::Matrix3d Solver::R_gimbal2world() const { return R_gimbal2world_; }

void Solver::set_R_gimbal2world(const Eigen::Quaterniond & q)
{
  Eigen::Matrix3d R_imubody2imuabs = q.toRotationMatrix();
  R_gimbal2world_ = R_imubody2imuabs * R_gimbal2imubody_;
}

//solvePnP（获得姿态）
void Solver::solve(Armor & armor) const
{
  const auto & object_points =
    (armor.type == ArmorType::big) ? BIG_ARMOR_POINTS : SMALL_ARMOR_POINTS;

  // IPPE 在平面目标接近正对时会给出两组镜像解（armor pitch 约为 ±15°），
  // 必须按装甲板安装倾角先验挑选，否则 yaw / 位置会在两解之间跳变
  cv::Vec3d rvec, tvec;
  std::vector<cv::Vec3d> rvecs, tvecs;
  const int sol_count = cv::solvePnPGeneric(
    object_points, armor.points, camera_matrix_, distort_coeffs_, rvecs, tvecs, false,
    cv::SOLVEPNP_IPPE);
  if (sol_count <= 0) {
    cv::solvePnP(
      object_points, armor.points, camera_matrix_, distort_coeffs_, rvec, tvec, false,
      cv::SOLVEPNP_IPPE);
  } else if (sol_count == 1) {
    rvec = rvecs[0];
    tvec = tvecs[0];
  } else {
    const double expected_pitch =
      (armor.name == ArmorName::outpost ? -15.0 : 15.0) * CV_PI / 180.0;
    double best_score = 1e10;
    for (int i = 0; i < sol_count; ++i) {
      cv::Mat cand_rmat;
      cv::Rodrigues(rvecs[i], cand_rmat);
      Eigen::Matrix3d cand_R_armor2camera;
      cv::cv2eigen(cand_rmat, cand_R_armor2camera);
      Eigen::Matrix3d cand_R_armor2world =
        R_gimbal2world_ * R_camera2gimbal_ * cand_R_armor2camera;
      auto cand_ypr = tools::eulers(cand_R_armor2world, 2, 1, 0);
      double score = std::abs(cand_ypr[1] - expected_pitch);
      if (score < best_score) {
        best_score = score;
        rvec = rvecs[i];
        tvec = tvecs[i];
      }
    }
  }

  Eigen::Vector3d xyz_in_camera;
  cv::cv2eigen(tvec, xyz_in_camera);
  armor.xyz_in_gimbal = R_camera2gimbal_ * xyz_in_camera + t_camera2gimbal_;
  armor.xyz_in_world = R_gimbal2world_ * armor.xyz_in_gimbal;

  cv::Mat rmat;
  cv::Rodrigues(rvec, rmat);
  Eigen::Matrix3d R_armor2camera;
  cv::cv2eigen(rmat, R_armor2camera);
  Eigen::Matrix3d R_armor2gimbal = R_camera2gimbal_ * R_armor2camera;
  Eigen::Matrix3d R_armor2world = R_gimbal2world_ * R_armor2gimbal;
  armor.ypr_in_gimbal = tools::eulers(R_armor2gimbal, 2, 1, 0);
  armor.ypr_in_world = tools::eulers(R_armor2world, 2, 1, 0);

  armor.ypd_in_world = tools::xyz2ypd(armor.xyz_in_world);
  
  // 平衡不做yaw优化，因为pitch假设不成立
  auto is_balance = (armor.type == ArmorType::big) &&
                    (armor.name == ArmorName::three || armor.name == ArmorName::four ||
                     armor.name == ArmorName::five);
  if (is_balance) return;

  optimize_yaw(armor);
}

std::vector<cv::Point2f> Solver::reproject_armor(
  const Eigen::Vector3d & xyz_in_world, double yaw, ArmorType type, ArmorName name) const
{
  auto sin_yaw = std::sin(yaw);
  auto cos_yaw = std::cos(yaw);

  auto pitch = (name == ArmorName::outpost) ? -15.0 * CV_PI / 180.0 : 15.0 * CV_PI / 180.0;
  auto sin_pitch = std::sin(pitch);
  auto cos_pitch = std::cos(pitch);

  // clang-format off
  const Eigen::Matrix3d R_armor2world {
    {cos_yaw * cos_pitch, -sin_yaw, cos_yaw * sin_pitch},
    {sin_yaw * cos_pitch,  cos_yaw, sin_yaw * sin_pitch},
    {         -sin_pitch,        0,           cos_pitch}
  };
  // clang-format on

  // get R_armor2camera t_armor2camera
  const Eigen::Vector3d & t_armor2world = xyz_in_world;
  Eigen::Matrix3d R_armor2camera =
    R_camera2gimbal_.transpose() * R_gimbal2world_.transpose() * R_armor2world;

  // t_armor2world = R_gimbal2world_ * t_armor2gimbal + t_gimbal2world = R_gimbal2world_ * t_armor2gimbal
  // => t_armor2gimbal = R_gimbal2world_.transpose() * t_armor2world
  // t_armor2gimbal = R_camera2gimbal_ * t_armor2camera + t_camera2gimbal_
  // => t_armor2camera = R_camera2gimbal_.transpose() * (t_armor2gimbal - t_camera2gimbal_)
  // = R_camera2gimbal_.transpose() * (R_gimbal2world_.transpose() * t_armor2world - t_camera2gimbal_)  
  Eigen::Vector3d t_armor2camera =
    R_camera2gimbal_.transpose() * (R_gimbal2world_.transpose() * t_armor2world - t_camera2gimbal_);

  // get rvec tvec
  cv::Vec3d rvec;
  cv::Mat R_armor2camera_cv;
  cv::eigen2cv(R_armor2camera, R_armor2camera_cv);
  cv::Rodrigues(R_armor2camera_cv, rvec);
  cv::Vec3d tvec(t_armor2camera[0], t_armor2camera[1], t_armor2camera[2]);

  // reproject
  std::vector<cv::Point2f> image_points;
  const auto & object_points = (type == ArmorType::big) ? BIG_ARMOR_POINTS : SMALL_ARMOR_POINTS;
  cv::projectPoints(object_points, rvec, tvec, camera_matrix_, distort_coeffs_, image_points);
  return image_points;
}



double Solver::oupost_reprojection_error(Armor armor, const double & pitch)
{
  // solve
  const auto & object_points =
    (armor.type == ArmorType::big) ? BIG_ARMOR_POINTS : SMALL_ARMOR_POINTS;

  // IPPE 在平面目标接近正对时会给出两组镜像解（armor pitch 约为 ±15°），
  // 必须按装甲板安装倾角先验挑选，否则 yaw / 位置会在两解之间跳变
  cv::Vec3d rvec, tvec;
  std::vector<cv::Vec3d> rvecs, tvecs;
  const int sol_count = cv::solvePnPGeneric(
    object_points, armor.points, camera_matrix_, distort_coeffs_, rvecs, tvecs, false,
    cv::SOLVEPNP_IPPE);
  if (sol_count <= 0) {
    cv::solvePnP(
      object_points, armor.points, camera_matrix_, distort_coeffs_, rvec, tvec, false,
      cv::SOLVEPNP_IPPE);
  } else if (sol_count == 1) {
    rvec = rvecs[0];
    tvec = tvecs[0];
  } else {
    const double expected_pitch =
      (armor.name == ArmorName::outpost ? -15.0 : 15.0) * CV_PI / 180.0;
    double best_score = 1e10;
    for (int i = 0; i < sol_count; ++i) {
      cv::Mat cand_rmat;
      cv::Rodrigues(rvecs[i], cand_rmat);
      Eigen::Matrix3d cand_R_armor2camera;
      cv::cv2eigen(cand_rmat, cand_R_armor2camera);
      Eigen::Matrix3d cand_R_armor2world =
        R_gimbal2world_ * R_camera2gimbal_ * cand_R_armor2camera;
      auto cand_ypr = tools::eulers(cand_R_armor2world, 2, 1, 0);
      double score = std::abs(cand_ypr[1] - expected_pitch);
      if (score < best_score) {
        best_score = score;
        rvec = rvecs[i];
        tvec = tvecs[i];
      }
    }
  }

  Eigen::Vector3d xyz_in_camera;
  cv::cv2eigen(tvec, xyz_in_camera);
  armor.xyz_in_gimbal = R_camera2gimbal_ * xyz_in_camera + t_camera2gimbal_;
  armor.xyz_in_world = R_gimbal2world_ * armor.xyz_in_gimbal;

  cv::Mat rmat;
  cv::Rodrigues(rvec, rmat);
  Eigen::Matrix3d R_armor2camera;
  cv::cv2eigen(rmat, R_armor2camera);
  Eigen::Matrix3d R_armor2gimbal = R_camera2gimbal_ * R_armor2camera;
  Eigen::Matrix3d R_armor2world = R_gimbal2world_ * R_armor2gimbal;
  armor.ypr_in_gimbal = tools::eulers(R_armor2gimbal, 2, 1, 0);
  armor.ypr_in_world = tools::eulers(R_armor2world, 2, 1, 0);

  armor.ypd_in_world = tools::xyz2ypd(armor.xyz_in_world);

  auto yaw = armor.ypr_in_world[0];
  auto xyz_in_world = armor.xyz_in_world;

  auto sin_yaw = std::sin(yaw);
  auto cos_yaw = std::cos(yaw);

  auto sin_pitch = std::sin(pitch);
  auto cos_pitch = std::cos(pitch);

  // clang-format off
  const Eigen::Matrix3d _R_armor2world {
    {cos_yaw * cos_pitch, -sin_yaw, cos_yaw * sin_pitch},
    {sin_yaw * cos_pitch,  cos_yaw, sin_yaw * sin_pitch},
    {         -sin_pitch,        0,           cos_pitch}
  };
  // clang-format on

  // get R_armor2camera t_armor2camera
  const Eigen::Vector3d & t_armor2world = xyz_in_world;
  Eigen::Matrix3d _R_armor2camera =
    R_camera2gimbal_.transpose() * R_gimbal2world_.transpose() * _R_armor2world;
  Eigen::Vector3d t_armor2camera =
    R_camera2gimbal_.transpose() * (R_gimbal2world_.transpose() * t_armor2world - t_camera2gimbal_);

  // get rvec tvec
  cv::Vec3d _rvec;
  cv::Mat R_armor2camera_cv;
  cv::eigen2cv(_R_armor2camera, R_armor2camera_cv);
  cv::Rodrigues(R_armor2camera_cv, _rvec);
  cv::Vec3d _tvec(t_armor2camera[0], t_armor2camera[1], t_armor2camera[2]);

  // reproject
  std::vector<cv::Point2f> image_points;
  cv::projectPoints(object_points, _rvec, _tvec, camera_matrix_, distort_coeffs_, image_points);

  auto error = 0.0;
  for (int i = 0; i < 4; i++) error += cv::norm(armor.points[i] - image_points[i]);
  return error;
}

void Solver::optimize_yaw(Armor & armor) const
{
  Eigen::Vector3d gimbal_ypr = tools::eulers(R_gimbal2world_, 2, 1, 0);

  constexpr double SEARCH_RANGE = 140.0;  // degree
  constexpr double HALF_RANGE = 70.0;
  constexpr double COARSE_STEP = 2.0;     // degree
  constexpr int COARSE_N = static_cast<int>(SEARCH_RANGE / COARSE_STEP) + 1;
  // 在云台朝向附近 ±70° 搜索（不提前 wrap yaw0，避免搜索区间被平移）
  const double yaw_origin = gimbal_ypr[0] - HALF_RANGE * CV_PI / 180.0;

  // 偏移角(度，0..140)到重投影误差
  auto error_at = [&](double offset_deg) {
    double yaw = tools::limit_rad(yaw_origin + offset_deg * CV_PI / 180.0);
    return armor_reprojection_error(armor, yaw, 0.0);
  };

  // 2° 粗搜采样
  std::vector<double> coarse_err(COARSE_N);
  for (int i = 0; i < COARSE_N; ++i) {
    coarse_err[i] = error_at(i * COARSE_STEP);
  }

  auto refine = [&](double center_offset) -> std::pair<double, double> {
    double a = std::max(0.0, center_offset - COARSE_STEP);
    double b = std::min(SEARCH_RANGE, center_offset + COARSE_STEP);
    constexpr double GR = 0.6180339887498949;
    double c = b - GR * (b - a);
    double d = a + GR * (b - a);
    double fc = error_at(c);
    double fd = error_at(d);
    for (int iter = 0; iter < 12; ++iter) {
      if (fc < fd) {
        b = d;
        d = c;
        fd = fc;
        c = b - GR * (b - a);
        fc = error_at(c);
      } else {
        a = c;
        c = d;
        fc = fd;
        d = a + GR * (b - a);
        fd = error_at(d);
      }
    }
    double off = 0.5 * (a + b);
    return {off, error_at(off)};
  };

  // 收集所有粗搜局部极小值（正对附近的平面目标 yaw 可能有两个镜像局部极小）
  struct Minimum
  {
    double offset;
    double error;
  };
  std::vector<Minimum> minima;
  for (int i = 0; i < COARSE_N; ++i) {
    bool le_left = (i == 0) || (coarse_err[i] <= coarse_err[i - 1]);
    bool le_right = (i == COARSE_N - 1) || (coarse_err[i] <= coarse_err[i + 1]);
    bool strict = (i == 0) || (coarse_err[i] < coarse_err[i - 1]) || (i == COARSE_N - 1) ||
                  (coarse_err[i] < coarse_err[i + 1]);
    if (le_left && le_right && strict) {
      auto [off, err] = refine(i * COARSE_STEP);
      minima.push_back({off, err});
    }
  }
  if (minima.empty()) {
    minima.push_back({0.0, 0.0});
  }
  std::sort(minima.begin(), minima.end(), [](const Minimum & a, const Minimum & b) {
    return a.error < b.error;
  });

  const double best_err = minima.front().error;
  armor.yaw_candidates.clear();
  // 保留重投影误差接近最优的候选，供上层结合目标几何/时序消歧
  for (const auto & m : minima) {
    if (m.error <= best_err * 1.5 + 3.0 && armor.yaw_candidates.size() < 4) {
      armor.yaw_candidates.push_back(
        tools::limit_rad(yaw_origin + m.offset * CV_PI / 180.0));
    }
  }

  armor.yaw_raw = armor.ypr_in_world[0];
  armor.ypr_in_world[0] = armor.yaw_candidates.front();
}

double Solver::SJTU_cost(
  const std::vector<cv::Point2f> & cv_refs, const std::vector<cv::Point2f> & cv_pts,
  const double & inclined) const
{
  std::size_t size = cv_refs.size();
  std::vector<Eigen::Vector2d> refs;
  std::vector<Eigen::Vector2d> pts;
  for (std::size_t i = 0u; i < size; ++i) {
    refs.emplace_back(cv_refs[i].x, cv_refs[i].y);
    pts.emplace_back(cv_pts[i].x, cv_pts[i].y);
  }
  double cost = 0.;
  for (std::size_t i = 0u; i < size; ++i) {
    std::size_t p = (i + 1u) % size;
    // i - p 构成线段。过程：先移动起点，再补长度，再旋转
    Eigen::Vector2d ref_d = refs[p] - refs[i];  // 标准
    Eigen::Vector2d pt_d = pts[p] - pts[i];
    // 长度差代价 + 起点差代价(1 / 2)（0 度左右应该抛弃)
    double pixel_dis =  // dis 是指方差平面内到原点的距离
      (0.5 * ((refs[i] - pts[i]).norm() + (refs[p] - pts[p]).norm()) +
       std::fabs(ref_d.norm() - pt_d.norm())) /
      ref_d.norm();
    double angular_dis = ref_d.norm() * tools::get_abs_angle(ref_d, pt_d) / ref_d.norm();
    // 平方可能是为了配合 sin 和 cos
    // 弧度差代价（0 度左右占比应该大）
    double cost_i =
      tools::square(pixel_dis * std::sin(inclined)) +
      tools::square(angular_dis * std::cos(inclined)) * 2.0;  // DETECTOR_ERROR_PIXEL_BY_SLOPE
    // 重投影像素误差越大，越相信斜率
    cost += std::sqrt(cost_i);
  }
  return cost;
}

double Solver::armor_reprojection_error(
  const Armor & armor, double yaw, const double & inclined) const
{
  auto image_points = reproject_armor(armor.xyz_in_world, yaw, armor.type, armor.name);
  auto error = 0.0;
  for (int i = 0; i < 4; i++) error += cv::norm(armor.points[i] - image_points[i]);
  // auto error = SJTU_cost(image_points, armor.points, inclined);

  return error;
}

// 世界坐标到像素坐标的转换
std::vector<cv::Point2f> Solver::world2pixel(const std::vector<cv::Point3f> & worldPoints)
{
  Eigen::Matrix3d R_world2camera = R_camera2gimbal_.transpose() * R_gimbal2world_.transpose();
  Eigen::Vector3d t_world2camera = -R_camera2gimbal_.transpose() * t_camera2gimbal_;

  cv::Mat rvec;
  cv::Mat tvec;
  cv::eigen2cv(R_world2camera, rvec);
  cv::eigen2cv(t_world2camera, tvec);

  std::vector<cv::Point3f> valid_world_points;
  for (const auto & world_point : worldPoints) {
    Eigen::Vector3d world_point_eigen(world_point.x, world_point.y, world_point.z);
    Eigen::Vector3d camera_point = R_world2camera * world_point_eigen + t_world2camera;

    if (camera_point.z() > 0) {
      valid_world_points.push_back(world_point);
    }
  }
  // 如果没有有效点，返回空vector
  if (valid_world_points.empty()) {
    return std::vector<cv::Point2f>();
  }
  std::vector<cv::Point2f> pixelPoints;
  cv::projectPoints(valid_world_points, rvec, tvec, camera_matrix_, distort_coeffs_, pixelPoints);
  return pixelPoints;
}
}  // namespace auto_aim