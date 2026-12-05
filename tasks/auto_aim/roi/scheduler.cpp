#include "scheduler.hpp"

#include <cmath>

namespace auto_aim::roi
{
namespace
{
// upstream 路径：完全交给原来的 use_roi 管理，本层不做任何裁剪决定。
DetectionPlan upstream_plan(
  const FrameContext & frame, const core::FrameEligibility & eligibility)
{
  DetectionPlan plan;
  plan.key = frame.key;
  plan.profile = ExecutionProfile::upstream_reference;
  plan.reason = Reason::upstream_profile;
  // upstream 的 crop 保持 nullopt：原路径自己管理 ROI。
  plan.crop.reset();

  if (!frame.timing.image_time_error_bound.has_value()) {
    // 时间语义未核实：原路径仍可检测，但记录原因供诊断。
    plan.reason = Reason::unverified_time_alignment;
  }
  if (!eligibility.allow_detection) {
    plan.mode = DetectionMode::skip;
    plan.reason = eligibility.detection_issue == core::FrameIssue::empty_image ? Reason::empty_image
      : eligibility.detection_issue == core::FrameIssue::duplicate_frame ? Reason::duplicate_frame
      : eligibility.detection_issue == core::FrameIssue::out_of_order_frame ? Reason::out_of_order_frame
      : Reason::pose_unavailable;
    plan.inference_budget = 0;
    return plan;
  }

  plan.mode = DetectionMode::upstream_reference;
  plan.inference_budget = 1;
  return plan;
}
}  // namespace

DetectionPlan choose_detection_plan(
  ExecutionProfile profile, const FrameContext & frame, const core::FrameEligibility & eligibility,
  const SnapshotResult & snapshot, const RoiBoundsResult & bounds, const SchedulerState & state,
  const RoiConfig & config)
{
  // ---- upstream：原路径语义不变 ----
  if (profile == ExecutionProfile::upstream_reference) {
    return upstream_plan(frame, eligibility);
  }

  DetectionPlan plan;
  plan.key = frame.key;
  plan.profile = profile;
  plan.network_size = config.fixed_network_size;
  plan.inference_budget = 0;

  // ---- 1. 资格优先：坏姿态 / 空图 ----
  // 资格不允许时，**即使旧 tracking 状态存在也不能绕过**。
  if (!eligibility.allow_detection) {
    plan.mode = DetectionMode::skip;
    plan.reason = eligibility.detection_issue == core::FrameIssue::empty_image ? Reason::empty_image
      : eligibility.detection_issue == core::FrameIssue::duplicate_frame ? Reason::duplicate_frame
      : eligibility.detection_issue == core::FrameIssue::out_of_order_frame ? Reason::out_of_order_frame
      : Reason::pose_unavailable;
    return plan;
  }

  // ---- 2. 帧顺序：重复/乱序不重复推理 ----
  if (state.last_processed.has_value()) {
    if (
      state.last_processed->stream_epoch == frame.key.stream_epoch &&
      state.last_processed->frame_id == frame.key.frame_id) {
      plan.mode = DetectionMode::skip;
      plan.reason = Reason::duplicate_frame;
      return plan;
    }
    if (state.last_processed->stream_epoch == frame.key.stream_epoch) {
      if (frame.key.frame_id < state.last_processed->frame_id) {
        plan.mode = DetectionMode::skip;
        plan.reason = Reason::out_of_order_frame;
        return plan;
      }
    } else {
      // 流切换：旧历史全部失效，从全图开始。
      plan.mode = DetectionMode::full_search;
      plan.reason = Reason::stream_changed;
      plan.inference_budget = 1;
      return plan;
    }
  }

  // ---- 3. ROI 未启用：修正后全图基线 ----
  if (!config.enabled) {
    plan.mode = DetectionMode::full_search;
    plan.reason = Reason::roi_disabled;
    plan.inference_budget = 1;
    return plan;
  }

  if (snapshot.estimate && snapshot.estimate->tracker_state == "lost") {
    plan.mode = DetectionMode::full_search;
    plan.reason = Reason::tracker_not_stable;
    plan.inference_budget = 1;
    return plan;
  }

  // ---- 4. 周期性全图：替代 ROI，不叠加 ----
  if (config.global_search_interval.has_value() && state.last_global_search_time.has_value()) {
    const Seconds since_search = frame.timing.image_time - *state.last_global_search_time;
    if (since_search >= *config.global_search_interval) {
      plan.mode = DetectionMode::periodic_full;
      plan.reason = Reason::periodic_search_due;
      plan.inference_budget = 1;
      return plan;
    }
  }

  // ---- 5. 没有快照 / 快照无效 → 全图 ----
  if (!snapshot.estimate.has_value()) {
    plan.mode = DetectionMode::full_search;
    plan.reason = snapshot.reason == core::EstimateFailure::none ? Reason::no_snapshot
                                                                 : Reason::stale_prior;
    plan.inference_budget = 1;
    return plan;
  }

  // ---- 6. 投影/包围盒失败 → 全图（不追加第二次推理）----
  if (!bounds.crop.has_value()) {
    plan.mode = DetectionMode::full_search;
    plan.reason = bounds.reason != Reason::none ? bounds.reason : Reason::invalid_roi;
    plan.inference_budget = 1;
    return plan;
  }

  // ---- 7. 学习到持续漏检 → 周期性全图接管 ----
  if (state.last_accepted_observation_time.has_value() && config.recover_after_miss.has_value()) {
    const Seconds since_accepted =
      frame.timing.image_time - *state.last_accepted_observation_time;
    if (since_accepted >= *config.recover_after_miss) {
      plan.mode = DetectionMode::full_search;
      plan.reason = Reason::sustained_miss;
      plan.inference_budget = 1;
      return plan;
    }
  }

  // ---- 8. 正常预测裁剪 ----
  plan.mode = DetectionMode::predicted_roi;
  plan.reason = Reason::none;
  plan.crop = bounds.crop;
  plan.inference_budget = 1;
  return plan;
}

SchedulerUpdate update_scheduler(
  const SchedulerState & previous, const FrameFeedback & feedback, const RoiConfig & config,
  std::optional<unsigned int> localizer_budget)
{
  SchedulerUpdate update;
  update.state = previous;

  // ---- 1. 拒绝乱序/重复 ----
  if (previous.last_processed.has_value()) {
    if (previous.last_processed->stream_epoch == feedback.key.stream_epoch) {
      if (feedback.key.frame_id < previous.last_processed->frame_id) {
        update.reason = Reason::out_of_order_frame;
        return update;
      }
      if (feedback.key.frame_id == previous.last_processed->frame_id) {
        update.reason = Reason::duplicate_frame;
        return update;
      }
    }
  }

  // ---- 2. 预算一致性：主检测每帧至多一次 ----
  if (feedback.inference_count > 1) {
    update.reason = Reason::invalid_configuration;
    return update;
  }

  // ---- 2b. 执行的模式必须与配置一致 ----
  // ROI 未启用时不可能执行预测裁剪；G3 不允许出现额外局部网络推理。
  if (!config.enabled && feedback.executed_mode == DetectionMode::predicted_roi) {
    update.reason = Reason::inconsistent_feedback;
    return update;
  }
  if (localizer_budget && feedback.localizer_inference_count > *localizer_budget) {
    // Caller supplies 0 for G3, or an explicit independently authorized G4 budget.
    update.reason = Reason::unsupported_backend;
    return update;
  }

  // ---- 3. 记录本帧 ----
  update.state.last_processed = feedback.key;
  update.state.last_processed_image_time = feedback.image_time;

  // ---- 4. 只有真实观测提交才续期观测时间 ----
  // 关联成功、纯预测、拒绝、raw_detection_count 都不能续期。
  if (feedback.last_accepted_observation_time.has_value()) {
    update.state.last_accepted_observation_time = feedback.last_accepted_observation_time;
  }

  // ---- 5. 目标代次 ----
  // 重捕获/初始化产生新代次；普通更新保持。
  if (feedback.target_generation != 0) {
    if (!update.state.target_generation.has_value() ||
        *update.state.target_generation != feedback.target_generation) {
      update.state.target_generation = feedback.target_generation;
    }
  }

  // ---- 6. 全图搜索时刻 ----
  if (
    feedback.executed_mode == DetectionMode::full_search ||
    feedback.executed_mode == DetectionMode::periodic_full ||
    feedback.executed_mode == DetectionMode::upstream_reference) {
    update.state.last_global_search_time = feedback.image_time;
  }

  update.reason = Reason::none;
  return update;
}

}  // namespace auto_aim::roi
