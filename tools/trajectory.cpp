#include "trajectory.hpp"

#include <cmath>

namespace tools
{
constexpr double g = 9.7833;

Trajectory::Trajectory(const double v0, const double d, const double h, const double k)
{
  // 二次空气阻力弹道（平射近似 v ≈ v_x）：
  // 真空抛物线 y = x·tanθ − g·x²/(2·v₀²·cos²θ) 中的二次项系数 a = g·d²/(2·v₀²)
  // 在阻力下被修正为 a = g·(e^{2kd} − 2kd − 1)/(4·k²·v₀²)，k→0 时退化为真空值；
  // 飞行时间 t = d/(v₀·cosθ) 被修正为 t = (e^{kd} − 1)/(k·v₀·cosθ)，k→0 时退化为真空值。
  // k = ½·ρ·C_d·A/m；42mm 弹丸 m=44.3g、C_d=0.47 时 k ≈ 9.0e-3 m⁻¹（占位理论值，以试射拟合为准）。
  const double kd = k * d;
  const bool with_drag = kd > 1e-9;
  auto a = g * d * d / (2 * v0 * v0);
  if (with_drag) {
    a = g * (std::expm1(2 * kd) - 2 * kd) / (4 * k * k * v0 * v0);
  }
  auto b = -d;
  auto c = a + h;
  auto delta = b * b - 4 * a * c;

  if (delta < 0) {
    unsolvable = true;
    return;
  }

  unsolvable = false;
  auto tan_pitch_1 = (-b + std::sqrt(delta)) / (2 * a);
  auto tan_pitch_2 = (-b - std::sqrt(delta)) / (2 * a);
  auto pitch_1 = std::atan(tan_pitch_1);
  auto pitch_2 = std::atan(tan_pitch_2);
  auto t_1 = with_drag ? std::expm1(kd) / (k * v0 * std::cos(pitch_1)) : d / (v0 * std::cos(pitch_1));
  auto t_2 = with_drag ? std::expm1(kd) / (k * v0 * std::cos(pitch_2)) : d / (v0 * std::cos(pitch_2));

  pitch = (t_1 < t_2) ? pitch_1 : pitch_2;
  fly_time = (t_1 < t_2) ? t_1 : t_2;
}

}  // namespace tools