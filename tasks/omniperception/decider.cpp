#include "decider.hpp"

#include <opencv2/core.hpp>

#include <algorithm>

#include "tools/logger.hpp"
#include "tools/yaml.hpp"

namespace omniperception
{
Decider::Decider(const std::string & config_path)
{
  auto yaml = tools::load(config_path);
  new_fov_h_ = tools::read<double>(yaml, "new_fov_h");
  new_fov_v_ = tools::read<double>(yaml, "new_fov_v");

  // 三个相机大致成 120°：左/右 USB 相机相对主相机光轴的安装偏角（度，逆时针为正）
  left_camera_yaw_ = tools::read<double>(yaml, "left_camera_yaw", 120.0);
  right_camera_yaw_ = tools::read<double>(yaml, "right_camera_yaw", -120.0);

  enemy_color_ =
    (tools::read<std::string>(yaml, "enemy_color", "red") == "red") ? auto_aim::Color::red
                                                                     : auto_aim::Color::blue;
  mode_ = tools::read<int>(yaml, "mode", 1);
}

auto_aim::ArmorPriority Decider::priority_of(auto_aim::ArmorName name) const
{
  using auto_aim::ArmorName;
  using auto_aim::ArmorPriority;

  // 与 26 赛季 Decider 相同的两套目标优先级（数字越小优先级越高）
  static const std::unordered_map<ArmorName, ArmorPriority> mode1 = {
    {ArmorName::one, ArmorPriority::second},
    {ArmorName::two, ArmorPriority::forth},
    {ArmorName::three, ArmorPriority::first},
    {ArmorName::four, ArmorPriority::first},
    {ArmorName::five, ArmorPriority::third},
    {ArmorName::sentry, ArmorPriority::third},
    {ArmorName::outpost, ArmorPriority::fifth},
    {ArmorName::base, ArmorPriority::fifth},
    {ArmorName::not_armor, ArmorPriority::fifth}};

  static const std::unordered_map<ArmorName, ArmorPriority> mode2 = {
    {ArmorName::two, ArmorPriority::first},
    {ArmorName::one, ArmorPriority::second},
    {ArmorName::three, ArmorPriority::second},
    {ArmorName::four, ArmorPriority::second},
    {ArmorName::five, ArmorPriority::second},
    {ArmorName::sentry, ArmorPriority::third},
    {ArmorName::outpost, ArmorPriority::third},
    {ArmorName::base, ArmorPriority::third},
    {ArmorName::not_armor, ArmorPriority::third}};

  static const std::unordered_map<ArmorName, ArmorPriority> mode_outpost = {
    {ArmorName::one, ArmorPriority::second},
    {ArmorName::three, ArmorPriority::second},
    {ArmorName::four, ArmorPriority::second},
    {ArmorName::five, ArmorPriority::second},
    {ArmorName::sentry, ArmorPriority::second},
    {ArmorName::outpost, ArmorPriority::first},
    {ArmorName::base, ArmorPriority::third},
    {ArmorName::not_armor, ArmorPriority::fifth}};

  const auto & map = (mode_ == 1) ? mode1 : mode2;
  auto it = map.find(name);
  return it != map.end() ? it->second : ArmorPriority::fifth;
}

void Decider::filter_and_prioritize(std::list<auto_aim::Armor> & armors) const
{
  // 过滤非敌方装甲板与无效目标
  armors.remove_if([&](const auto_aim::Armor & a) {
    return a.color != enemy_color_ || a.name == auto_aim::ArmorName::not_armor;
  });

  for (auto & armor : armors) armor.priority = priority_of(armor.name);

  // 优先级高在前；同优先级选更靠近画面中心的
  armors.sort([](const auto_aim::Armor & a, const auto_aim::Armor & b) {
    if (a.priority != b.priority) return a.priority < b.priority;
    const cv::Point2f center(0.5f, 0.5f);
    return cv::norm(a.center_norm - center) < cv::norm(b.center_norm - center);
  });
}

std::optional<SideObservation> Decider::select(
  const std::vector<DetectionResult> & detection_queue) const
{
  std::optional<SideObservation> best;
  for (const auto & dr : detection_queue) {
    if (dr.armors.empty()) continue;

    const auto & armor = dr.armors.front();
    if (armor.color != enemy_color_ || armor.name == auto_aim::ArmorName::not_armor) continue;

    const auto priority = priority_of(armor.name);
    if (
      !best.has_value() || priority < best->priority ||
      (priority == best->priority && dr.timestamp > best->timestamp)) {
      SideObservation obs;
      obs.valid = true;
      obs.delta_yaw = dr.delta_yaw;
      obs.delta_pitch = dr.delta_pitch;
      obs.camera = dr.camera_name;
      obs.priority = priority;
      obs.timestamp = dr.timestamp;
      best = obs;
    }
  }
  return best;
}

io::Command Decider::decide(const std::vector<DetectionResult> & detection_queue) const
{
  auto obs = select(detection_queue);
  if (!obs.has_value()) return io::Command{false, false, 0, 0};

  tools::logger()->info(
    "omniperceptron find {} (priority={}), delta yaw is {:.4f}", obs->camera,
    static_cast<int>(obs->priority), obs->delta_yaw * 57.3);

  return io::Command{true, false, obs->delta_yaw, obs->delta_pitch};
}

Eigen::Vector2d Decider::delta_angle(
  const std::list<auto_aim::Armor> & armors, const std::string & camera) const
{
  Eigen::Vector2d delta_angle;
  if (armors.empty()) return Eigen::Vector2d::Zero();

  const auto & armor = armors.front();
  const double yaw_offset = camera == "left"  ? left_camera_yaw_
                            : camera == "right" ? right_camera_yaw_
                                                : 0.0;
  if (camera != "left" && camera != "right") {
    tools::logger()->warn("Unknown side camera name '{}', returning zero delta angle.", camera);
    return Eigen::Vector2d::Zero();
  }

  // x 向右为正、y 向下为正；yaw 逆时针（向左）为正、pitch 抬头为正
  delta_angle[0] = yaw_offset + (new_fov_h_ / 2) - armor.center_norm.x * new_fov_h_;
  delta_angle[1] = (0.5 - armor.center_norm.y) * new_fov_v_;
  return delta_angle;
}

}  // namespace omniperception
