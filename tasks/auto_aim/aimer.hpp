#ifndef AUTO_AIM__AIMER_HPP
#define AUTO_AIM__AIMER_HPP

#include <Eigen/Dense>
#include <chrono>
#include <list>

#include "io/command.hpp"  // Command + ShootMode，无 CAN 依赖
#include "target.hpp"

namespace auto_aim
{

struct AimPoint
{
  bool valid;
  Eigen::Vector4d xyza;
};

// V2/G0：角速度与半径用具名状态读取；正/负高速只在方向语义上不同。
struct RotationRegime
{
  double signed_yaw_rate_rad_s = 0;
  double absolute_yaw_rate_rad_s = 0;
  bool high_speed = false;
};
RotationRegime evaluate_rotation_regime(
  const core::KinematicState & state, double decision_speed_rad_s);

// [M06] 测试接缝：只暴露"给定目标下真实选择策略"的只读入口，
// 不改变任何成员可见性，也不参与生产路径。
struct AimerChoiceProbe;

class Aimer
{
  friend struct AimerChoiceProbe;
public:
  AimPoint debug_aim_point;
  explicit Aimer(const std::string & config_path);
  io::Command aim(
    std::list<Target> targets, std::chrono::steady_clock::time_point timestamp, double bullet_speed,
    bool to_now = true);

  io::Command aim(
    std::list<Target> targets, std::chrono::steady_clock::time_point timestamp, double bullet_speed,
    io::ShootMode shoot_mode, bool to_now = true);

  io::Command aim_legacy_reference(
    std::list<Target> targets, std::chrono::steady_clock::time_point timestamp, double bullet_speed,
    io::ShootMode shoot_mode, bool to_now = true);

  // U 参考：仅由 upstream_reference 分支及独立对照测试调用。
  // 逐项保留原实现的两处语义：高速延时只认正角速度；瞄准点分支只看
  // |radius| <= 2。生产 aim() 已改为具名状态 + |yaw_rate|，不得再走这里。
  io::Command aim_legacy_reference(
    std::list<Target> targets, std::chrono::steady_clock::time_point timestamp, double bullet_speed,
    bool to_now = true);

private:
  double yaw_offset_;
  std::optional<double> left_yaw_offset_, right_yaw_offset_;
  double pitch_offset_;
  double comming_angle_;
  double leaving_angle_;
  double lock_id_ = -1;
  double high_speed_delay_time_;
  double low_speed_delay_time_;
  double decision_speed_;

  enum class RotationPolicy { corrected_regime, legacy_radius_gate };
  AimPoint choose_aim_point(const Target & target, RotationPolicy policy);
  io::Command aim_impl(
    std::list<Target> targets, std::chrono::steady_clock::time_point timestamp, double bullet_speed,
    bool to_now, RotationPolicy policy);
};

}  // namespace auto_aim

#endif  // AUTO_AIM__AIMER_HPP
