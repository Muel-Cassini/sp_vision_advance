#include "snapshot.hpp"

#include <cmath>

#include "tasks/auto_aim/core/estimate.hpp"

namespace auto_aim::roi
{
namespace
{
// 只读检查：这份快照是否还能用来预测到本帧。
// 任何一条不满足都回全图，绝不用"小协方差"当可用性证明。
Reason check_snapshot_validity(
  const TrackingSnapshot & snapshot, const FrameContext & frame,
  const core::FrameEligibility & eligibility, const core::GeometryContext & geometry,
  const RoiConfig & config)
{
  // ---- 1. 本帧资格 ----
  // 裁剪资格与更新资格是分开的：姿态可用但时间未核实，也可能只允许检测。
  if (!eligibility.allow_predictive_crop) {
    if (!eligibility.allow_state_update) return Reason::pose_unavailable;
    return Reason::unverified_time_alignment;
  }

  // ---- 2. 快照本身合法 ----
  if (core::validate_estimate(snapshot) != core::EstimateFailure::none) {
    return Reason::invalid_target;
  }
  if (snapshot.initialization != core::Initialization::valid) return Reason::invalid_target;
  if (snapshot.model.armor_count < 2 || snapshot.model.armor_count > 4) {
    return Reason::invalid_target;
  }

  if (snapshot.source_frame.stream_epoch != frame.key.stream_epoch) return Reason::stream_changed;

  if (snapshot.tracker_state == "lost") return Reason::tracker_not_stable;

  // ---- 3. 标定必须一致 ----
  if (
    !snapshot.calibration_key.empty() && !frame.calibration_key.empty() &&
    snapshot.calibration_key != frame.calibration_key) {
    return Reason::calibration_mismatch;
  }

  // ---- 4. 几何必须在当前目录中且仍允许投影 ----
  if (
    snapshot.model.geometry.definition_key.empty() ||
    geometry.catalog.definitions.empty()) {
    // 未知几何：只检测，不做预测裁剪。
    return Reason::geometry_unconfirmed;
  }

  if (snapshot.model.geometry_catalog_revision != geometry.catalog.revision)
    return Reason::geometry_definition_mismatch;

  const core::ArmorGeometry * resolved = nullptr;
  for (const auto & definition : geometry.catalog.definitions) {
    if (definition.definition_key == snapshot.model.geometry.definition_key) {
      resolved = &definition;
      break;
    }
  }
  if (resolved == nullptr) {
    // 目录版本变更使旧先验失效。
    return Reason::geometry_definition_mismatch;
  }

  const core::GeometryReadiness readiness = core::evaluate_geometry_readiness(*resolved, geometry);
  if (!readiness.allow_predictive_projection) {
    // 合法 PnP 但缺 ROI 支撑：不是"错"，只是不能裁剪。
    return Reason::missing_roi_support;
  }

  // ---- 5. 时间：只能用已知的观测时刻，且不允许负 dt ----
  // EstimateSnapshot::last_accepted_observation_time 是 TimePoint（非 optional）。
  // 默认构造的零值代表"从未有过真实观测"：用 epoch 判断而不是猜。
  if (snapshot.last_accepted_observation_time == core::TimePoint{}) {
    return Reason::missing_observation_time;
  }
  const Seconds observation_age =
    frame.timing.image_time - snapshot.last_accepted_observation_time;
  if (observation_age.count() < 0) {
    // 图像时刻早于最后一次观测：时钟/顺序问题，禁止负 dt。
    return Reason::negative_prediction_dt;
  }

  if (config.max_prior_age.has_value() && observation_age > *config.max_prior_age) {
    return Reason::stale_prior;
  }
  if (config.max_prediction_dt.has_value()) {
    const Seconds prediction_dt = frame.timing.image_time - snapshot.state_time;
    if (prediction_dt.count() < 0) return Reason::negative_prediction_dt;
    if (prediction_dt > *config.max_prediction_dt) return Reason::stale_prior;
  }

  return Reason::none;
}
}  // namespace

PredictionResult predict_to_frame(
  const TrackingSnapshot & snapshot, const FrameContext & frame,
  const core::FrameEligibility & eligibility, const core::GeometryContext & geometry,
  const RoiConfig & config)
{
  PredictionResult result;
  result.key = frame.key;

  const Reason reason = check_snapshot_validity(snapshot, frame, eligibility, geometry, config);
  if (reason != Reason::none) {
    result.reason = reason;
    return result;
  }

  // ---- 纯预测：复用 core::propagate_estimate，绝不另写运动方程 ----
  const core::EstimateResult propagated =
    core::propagate_estimate(snapshot, frame.timing.image_time);
  if (!propagated.estimate.has_value() || propagated.reason != core::EstimateFailure::none) {
    result.reason = Reason::invalid_target;
    return result;
  }

  // 传播后的预测只用于 ROI 查询：不改正式滤波、不改观测时间、不改代次。
  result.estimate = *propagated.estimate;
  result.reason = Reason::none;
  return result;
}

}  // namespace auto_aim::roi
