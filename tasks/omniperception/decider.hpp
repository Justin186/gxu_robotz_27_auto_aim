#ifndef OMNIPERCEPTION__DECIDER_HPP
#define OMNIPERCEPTION__DECIDER_HPP

#include <chrono>
#include <list>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

#include <Eigen/Dense>

#include "detection.hpp"
#include "io/command.hpp"
#include "tasks/auto_aim/armor.hpp"
#include "tasks/auto_aim/target.hpp"

namespace omniperception
{
// 侧向相机的一次最优观测（已过滤、带优先级）。
struct SideObservation
{
  bool valid = false;
  double delta_yaw = 0;    // rad，相对当前云台/主相机光轴的偏角（逆时针为正）
  double delta_pitch = 0;  // rad，抬头为正
  std::string camera;      // "left" / "right"
  auto_aim::ArmorPriority priority = auto_aim::ArmorPriority::fifth;
  std::chrono::steady_clock::time_point timestamp;
};

// 侧向感知的决策层：拿到"侧向相机看到了什么"，算出云台该往哪转。
//
// 27 赛季为两路侧向 USB 相机（左 / 右，主相机是海康、归自瞄用），这里不再持有
// 相机、也不再自己跑 YOLO —— 检测由 Perceptron 在后台线程做，结果通过队列送过来。
// 这些方法都是纯函数（不读写任何可变成员），因此可以跨线程调用：
//   filter_and_prioritize / delta_angle 跑在 Perceptron 推理线程，也用于主相机检测
//   select                              跑在控制线程
class Decider
{
public:
  Decider(const std::string & config_path);

  // 从侧向相机的检测结果里挑一个，给出相对当前云台角度的偏转量
  io::Command decide(const std::vector<DetectionResult> & detection_queue) const;

  // 过滤非敌方装甲板，按 yaml 的 mode 写入装甲板优先级并排序（高优先级在前）
  void filter_and_prioritize(std::list<auto_aim::Armor> & armors) const;

  // 从侧向检测队列里选出优先级最高的一个观测（同优先级取最新的）
  std::optional<SideObservation> select(
    const std::vector<DetectionResult> & detection_queue) const;

  // 单块装甲相对相机光轴的角度（度）；左/右相机的安装偏角来自 yaml
  Eigen::Vector2d delta_angle(
    const std::list<auto_aim::Armor> & armors, const std::string & camera) const;

  auto_aim::ArmorPriority priority_of(auto_aim::ArmorName name) const;

private:
  // 侧向 USB 相机实际使用的视场角（度），来自 yaml 的 new_fov_h / new_fov_v
  double new_fov_h_ = 0;
  double new_fov_v_ = 0;
  // 侧向相机相对主相机光轴的安装偏角（度，逆时针为正），三个相机约成 120°
  double left_camera_yaw_ = 120.0;
  double right_camera_yaw_ = -120.0;
  auto_aim::Color enemy_color_ = auto_aim::Color::red;
  int mode_ = 1;
};

}  // namespace omniperception

#endif  // OMNIPERCEPTION__DECIDER_HPP
