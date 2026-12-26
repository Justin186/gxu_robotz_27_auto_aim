#ifndef TOOLS__TRAJECTORY_HPP
#define TOOLS__TRAJECTORY_HPP

namespace tools
{
struct Trajectory
{
  bool unsolvable;
  double fly_time;
  double pitch;  // 抬头为正

  // 二次空气阻力弹道（平射近似），k=0 时退化为真空弹道
  // v0 子弹初速度大小，单位：m/s
  // d 目标水平距离，单位：m
  // h 目标竖直高度，单位：m
  // k  空气阻力系数，单位：m^-1，k = ½·ρ·C_d·A/m
  Trajectory(const double v0, const double d, const double h, const double k = 0.0);
};

}  // namespace tools

#endif  // TOOLS__TRAJECTORY_HPP