#include "control.hpp"

#include <cmath>

#include "tasks/auto_aim/aimer.hpp"
#include "tasks/auto_aim/shooter.hpp"

namespace auto_aim::runtime
{
namespace
{
bool same_frame(const core::FrameKey & a, const core::FrameKey & b)
{
  return a.stream_epoch == b.stream_epoch && a.frame_id == b.frame_id;
}
}  // namespace

ControlEligibility evaluate_control_input(
  const ControlInput & input, const core::GeometryContext & geometry, const ControlPolicy & policy)
{
  ControlEligibility eligibility;
  eligibility.key = input.frame.key;
  eligibility.allow_aim = false;
  eligibility.allow_shoot_evaluation = false;
  eligibility.has_fresh_measurement = false;

  // ---- 1. 资格：坏姿态/跳过帧绝不允许旧目标重新包装成"新鲜找到" ----
  if (!input.eligibility.allow_state_update) {
    eligibility.reason = input.eligibility.update_issue == core::FrameIssue::pose_unavailable
                           ? roi::Reason::pose_unavailable
                           : roi::Reason::state_update_forbidden;
    return eligibility;
  }

  // ---- 2. 反馈必须是**本帧**的 ----
  // 复用上一帧缓存是最容易犯也最难发现的错误：帧键必须完全一致。
  if (!same_frame(input.feedback.key, input.frame.key) || input.feedback.skipped ||
      input.feedback.image_time != input.frame.timing.image_time) {
    eligibility.reason = roi::Reason::inconsistent_feedback;
    return eligibility;
  }

  if (!input.estimate) { eligibility.reason = roi::Reason::no_snapshot; return eligibility; }
  const auto & estimate = *input.estimate;
  if (core::validate_estimate(estimate) != core::EstimateFailure::none ||
      estimate.state_time != input.frame.timing.image_time ||
      !same_frame(estimate.source_frame, input.frame.key) ||
      estimate.target_generation != input.feedback.target_generation ||
      estimate.calibration_key != input.frame.calibration_key ||
      estimate.model.geometry_catalog_revision != geometry.catalog.revision) {
    eligibility.reason = roi::Reason::inconsistent_feedback; return eligibility;
  }
  bool geometry_found = false;
  for (const auto & definition : geometry.catalog.definitions)
    if (definition.definition_key == estimate.model.geometry.definition_key)
      geometry_found = true;
  if (!geometry_found) { eligibility.reason = roi::Reason::geometry_definition_mismatch; return eligibility; }
  // ---- 5. 观测年龄：必须来自**真实**观测时刻，不是本帧时刻 ----
  if (input.estimate.has_value()) {
    if (input.estimate->last_accepted_observation_time != core::TimePoint{}) {
      const core::Seconds observation_age =
        std::max(input.frame.timing.image_time, input.output_time) - input.estimate->last_accepted_observation_time;
      eligibility.observation_age = observation_age;

      if (observation_age.count() < 0) {
        // 图像时刻早于观测时刻：时钟不一致，不能据此瞄准。
        eligibility.reason = roi::Reason::negative_prediction_dt;
        return eligibility;
      }

      // 本帧是否算"新鲜测量"：只有本帧真的提交过观测才算。
      eligibility.has_fresh_measurement =
        input.feedback.formal_commit_count > 0 &&
        input.feedback.last_accepted_observation_time.has_value() &&
        *input.feedback.last_accepted_observation_time == input.frame.timing.image_time;

      // 策略给出的年龄上限：未配置就不额外限制，但配置了就必须遵守。
      if (policy.maximum_observation_age.has_value() &&
          observation_age > *policy.maximum_observation_age) {
        eligibility.reason = roi::Reason::stale_prior;
        return eligibility;
      }
    } else {
      // 从未有真实观测：纯预测状态。只有显式允许才能用。
      if (!policy.allow_prediction_only) {
        eligibility.reason = roi::Reason::missing_observation_time;
        return eligibility;
      }
    }
  }

  if (!eligibility.has_fresh_measurement && !policy.allow_prediction_only) {
    eligibility.reason = roi::Reason::missing_observation_time;
    return eligibility;
  }
  if (!eligibility.observation_age ||
      (!eligibility.has_fresh_measurement && !policy.maximum_observation_age)) {
    eligibility.reason = roi::Reason::missing_observation_time;
    return eligibility;
  }
  // ---- 6. 允许 ----
  eligibility.allow_aim = true;
  eligibility.allow_shoot_evaluation = eligibility.has_fresh_measurement;
  eligibility.reason = roi::Reason::none;
  return eligibility;
}

io::Command evaluate_and_gate_control(
  Aimer & aimer, Shooter & shooter, const std::list<Target> & targets, const ControlInput & input,
  const ControlEligibility & permission, const ControlEnvironment & environment)
{
  // ---- 1. 前置许可 ----
  if (!permission.allow_aim) return io::Command{false, false, 0, 0};
  if (targets.empty()) return io::Command{false, false, 0, 0};
  if (!same_frame(permission.key, input.frame.key)) {
    // 许可不是这一帧的：拒绝，不借用别的帧的许可。
    return io::Command{false, false, 0, 0};
  }

  // ---- 2. 使用**独立副本**调用原 Aimer ----
  // 传值即拷贝：Aimer 内部的 predict 只改副本，不写 Tracker。
  std::list<Target> targets_copy = targets;

  io::Command command = aimer.aim(
    targets_copy, input.frame.timing.image_time, environment.bullet_speed_m_s,
    environment.shoot_mode_key == "left_shoot" ? io::left_shoot :
      environment.shoot_mode_key == "right_shoot" ? io::right_shoot : io::both_shoot,
    environment.predict_to_now);

  // ---- 3. 射击评估：仍需许可 ----
  if (command.control && permission.allow_shoot_evaluation) {
    const bool allowed = shooter.shoot(
      command, aimer, targets_copy, Eigen::Vector3d(
                                     environment.gimbal_ypr_rad[0], environment.gimbal_ypr_rad[1],
                                     environment.gimbal_ypr_rad[2]));
    command.shoot = allowed;
  } else {
    command.shoot = false;
  }

  // ---- 4. Shooter 之后再次约束 ----
  // 即使 Shooter 说可以打，只要许可被收回就不打。
  if (!permission.allow_shoot_evaluation) command.shoot = false;
  if (!permission.allow_aim) {
    command.control = false;
    command.shoot = false;
  }

  // ---- 5. 不发送任何 CAN/ROS：这里只返回命令 ----
  return command;
}

bool allow_recovery_control(const core::FrameContext &, const core::FramePolicy &, core::TimePoint)
{
  return false;  // No original processing decision: never reconstruct one here.
}

bool allow_recovery_control(const ControlInput & input, const core::FramePolicy & policy)
{
  if (!input.eligibility.allow_detection || !input.eligibility.allow_state_update ||
      input.feedback.skipped || !input.feedback.state_update_permitted ||
      input.feedback.executed_mode == roi::DetectionMode::skip ||
      !same_frame(input.feedback.key, input.frame.key) ||
      input.feedback.image_time != input.frame.timing.image_time ||
      input.output_time < input.frame.timing.image_time) return false;
  // This evaluation only tightens the inherited decision (e.g. after a slow
  // auxiliary-camera inference). It cannot reopen a skipped/duplicate frame.
  const auto current = core::evaluate_frame(input.frame, {}, policy, input.output_time);
  return current.allow_detection && current.allow_state_update;
}

}  // namespace auto_aim::runtime
