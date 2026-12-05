#ifndef AUTO_AIM__RUNTIME__CONTROL_HPP
#define AUTO_AIM__RUNTIME__CONTROL_HPP
#include "tracking_result.hpp"
#include "tasks/auto_aim/core/time_alignment.hpp"
#include "tasks/auto_aim/roi/scheduler.hpp"
#include "io/command.hpp"
namespace auto_aim { class Aimer; class Shooter; }

namespace auto_aim::runtime
{
struct ControlPolicy
{
  bool allow_prediction_only = false;
  std::optional<core::Seconds> maximum_observation_age;
};
struct ControlEnvironment
{
  double bullet_speed_m_s = 0;
  std::array<double, 3> gimbal_ypr_rad{};
  std::string shoot_mode_key;
  bool predict_to_now = true;
};
struct ControlInput
{
  core::FrameContext frame;
  core::TimePoint output_time{};
  core::FrameEligibility eligibility;
  roi::FrameFeedback feedback;
  std::optional<core::EstimateSnapshot> estimate;
};
struct ControlEligibility
{
  core::FrameKey key;
  bool allow_aim = false, allow_shoot_evaluation = false;
  bool has_fresh_measurement = false;
  std::optional<core::Seconds> observation_age;
  roi::Reason reason = roi::Reason::state_update_forbidden;
};
// A raw frame carries no processing/sequence decision and cannot authorize recovery.
// Keep this overload fail-closed for source compatibility with earlier callers.
bool allow_recovery_control(const core::FrameContext &, const core::FramePolicy &, core::TimePoint now);
// Inherit this processing result; rechecking age may only revoke its permission.
bool allow_recovery_control(const ControlInput &, const core::FramePolicy &);
// 不看缓存tracker.state()猜本帧资格；帧键、状态时刻、代次/资产/观测年龄必须一致。
// 坏姿态/跳过/失效资产禁止旧目标重新包装成新鲜找到；短漏检仅按显式策略沿用预测。
ControlEligibility evaluate_control_input(
  const ControlInput & input, const core::GeometryContext & geometry, const ControlPolicy & policy);
// 调用原Aimer/Shooter，使用独立目标副本。不给ROI/Tracker写回未来命中状态。
// 最终许可在Shooter之后再次约束；不发送CAN/ROS，不改变原敌我/无敌/优先级规则。
io::Command evaluate_and_gate_control(
  Aimer & aimer, Shooter & shooter, const std::list<Target> & targets,
  const ControlInput & input, const ControlEligibility & permission, const ControlEnvironment & environment);
}  // namespace auto_aim::runtime
#endif
