#include "pipeline.hpp"

#include <cmath>

#include "detection_frame.hpp"
#include "predictor.hpp"
#include "scheduler.hpp"
#include "tasks/auto_aim/solver.hpp"
#include "tasks/auto_aim/tracker.hpp"
#include "transform.hpp"

namespace auto_aim::roi
{
PreparedFrame prepare_frame(
  const FrameContext & frame, const core::FrameEligibility & eligibility, const Tracker & tracker,
  const Solver & solver, const SchedulerState & state, const PipelineConfig & config,
  const PlanningEvidence & planning)
{
  PreparedFrame prepared;
  prepared.frame = frame;
  prepared.eligibility = eligibility;
  prepared.configuration_revision = config.revision;
  prepared.corner_refinement = config.corner_refinement;

  // ---- 1. 只读快照 ----
  // 不写回、不改收敛计数、不刷新观测时间。
  prepared.snapshot = tracker.estimator_snapshot(frame.calibration_key, config.geometry);

  // ---- 2. 预测到本帧（仅当快照可用）----
  if (prepared.snapshot.estimate.has_value()) {
    prepared.prediction =
      predict_to_frame(*prepared.snapshot.estimate, frame, eligibility, config.geometry, config.roi);

    // ---- 3. 投影候选固定支撑 ----
    if (prepared.prediction.estimate.has_value()) {
      prepared.projection = project_candidate_armors(
        *prepared.prediction.estimate, solver, frame, config.roi);

      // ---- 4. 联合包围盒 ----
      if (!prepared.projection.candidates.empty()) {
        Seconds since_accepted{0};
        if (prepared.snapshot.estimate->last_accepted_observation_time != core::TimePoint{}) {
          since_accepted =
            frame.timing.image_time - prepared.snapshot.estimate->last_accepted_observation_time;
        }
        prepared.bounds =
          build_roi_bounds(prepared.projection, frame, since_accepted, config.roi);
      } else {
        prepared.bounds.key = frame.key;
        prepared.bounds.reason = prepared.projection.reason != Reason::none
                                   ? prepared.projection.reason
                                   : Reason::no_projectable_candidates;
      }
    } else {
      prepared.projection.key = frame.key;
      prepared.projection.reason = prepared.prediction.reason;
      prepared.bounds.key = frame.key;
      prepared.bounds.reason = prepared.prediction.reason;
    }
  } else {
    prepared.prediction.key = frame.key;
    prepared.prediction.reason = Reason::no_snapshot;
    prepared.projection.key = frame.key;
    prepared.projection.reason = Reason::no_snapshot;
    prepared.bounds.key = frame.key;
    prepared.bounds.reason = Reason::no_snapshot;
  }

  // ---- 5. G4 不确定性：真正扩张 ROI，而不是只算一个诊断值 ----
  if (config.uncertainty.enabled && prepared.prediction.estimate.has_value()) {
    prepared.uncertainty = assess_projection_uncertainty(
      *prepared.prediction.estimate, solver, frame, prepared.projection,
      planning.projection_errors, config.uncertainty);

    if (
      prepared.uncertainty->reason == Reason::none &&
      prepared.bounds.crop.has_value()) {
      // 扩张后的 bounds 必须成为本帧唯一计划来源；失败时保守退回全图。
      const RoiBoundsResult expanded = expand_uncertain_bounds(
        prepared.bounds, prepared.projection, *prepared.uncertainty, frame,
        planning.armor_switch_or_model_mismatch, config.roi, config.uncertainty);
      if (expanded.reason == Reason::none && expanded.crop.has_value()) {
        prepared.bounds = expanded;
      } else if (expanded.reason == Reason::excessive_roi_area) {
        // 过度扩张：明确失败并让调度器走全图，不用一个被截断的小框冒充安全。
        prepared.bounds.crop.reset();
        prepared.bounds.reason = Reason::excessive_roi_area;
      } else {
        prepared.bounds.crop.reset();
        prepared.bounds.reason = expanded.reason != Reason::none
                                   ? expanded.reason
                                   : Reason::invalid_projection;
      }
    } else if (prepared.uncertainty->reason != Reason::none) {
      // 无法可靠包络：退回全图，且不宣称概率覆盖。
      prepared.bounds.crop.reset();
      prepared.bounds.reason = prepared.uncertainty->reason;
    }
  }

  // Schedule first: periodic/full-search frames must select using the full image,
  // never a small tensor justified only by the discarded ROI.
  prepared.plan = choose_detection_plan(
    config.profile, frame, eligibility, prepared.snapshot, prepared.bounds, state, config.roi);

  if (config.resolution.enabled && prepared.plan.mode != DetectionMode::skip) {
    RoiBoundsResult executed_bounds = prepared.bounds;
    if (prepared.plan.mode != DetectionMode::predicted_roi) {
      executed_bounds.key = frame.key;
      executed_bounds.crop.reset();
      executed_bounds.reason = prepared.plan.reason;
    }
    ProjectedFeatureScale scale;
    scale.key = frame.key;
    if (prepared.prediction.estimate.has_value()) {
      scale = estimate_projected_feature_scale(*prepared.prediction.estimate, solver, frame);
    }
    prepared.resolution = choose_roi_and_input(
      frame, executed_bounds, scale, planning.previous_quality, planning.resolution_state,
      planning.prepared_variants, config.resolution);
    if (!prepared.resolution->variant_key.empty()) {
      prepared.plan.network_size = prepared.resolution->network_size;
      prepared.plan.variant_key = prepared.resolution->variant_key;
    } else {
      prepared.plan.mode = DetectionMode::skip;
      prepared.plan.inference_budget = 0;
      prepared.plan.reason = prepared.resolution->reason;
    }
  }

  return prepared;
}

DetectionFrame detect_prepared_frame(
  YOLO & detector, const cv::Mat & original_image, const PreparedFrame & prepared,
  PreparedModelPool * variants)
{
  DetectionFrame result;
  result.key = prepared.frame.key;
  result.executed_mode = prepared.plan.mode;
  result.reason = prepared.plan.reason;

  // ---- 1. 计划为跳过：不推理，但仍返回本帧帧键 ----
  if (prepared.plan.mode == DetectionMode::skip) {
    result.inference_count = 0;
    return result;
  }
  if (original_image.empty()) {
    result.executed_mode = DetectionMode::skip;
    result.reason = Reason::empty_image;
    result.inference_count = 0;
    return result;
  }
  if (prepared.plan.inference_budget == 0) {
    // 没有预算就不推理：绝不"先跑一次再说"。
    result.executed_mode = DetectionMode::skip;
    result.reason = Reason::invalid_configuration;
    result.inference_count = 0;
    return result;
  }

  // ---- 2. G4 局部网络：必须先有已预热实例，缺模块明确拒绝 ----
  if (prepared.resolution.has_value()) {
    if (variants == nullptr) {
      // 请求了 G4 档位但没有准备模型池：明确失败，不静默退回全图。
      result.executed_mode = DetectionMode::skip;
      result.reason = Reason::unsupported_backend;
      result.inference_count = 0;
      return result;
    }
  }

  // ---- 3. G4 档位：必须真的用该实例的输入张量 ----
  if (
    variants != nullptr && !prepared.plan.variant_key.empty() &&
    prepared.plan.network_size.width > 0 && prepared.plan.network_size.height > 0) {
    DetectionPlan execution_plan = prepared.plan;
    if (!execution_plan.crop &&
        (execution_plan.mode == DetectionMode::full_search ||
         execution_plan.mode == DetectionMode::periodic_full)) {
      execution_plan.crop = CropRect{0, 0, prepared.frame.original_size.width,
                                    prepared.frame.original_size.height};
    }
    const NetworkInputResult input =
      prepare_network_input(original_image, prepared.frame, execution_plan);
    if (!input.input.has_value()) {
      result.executed_mode = DetectionMode::skip;
      result.reason = input.reason;
      result.inference_count = 0;
      return result;
    }

    const NetworkDetections decoded =
      variants->infer_and_decode(prepared.plan.variant_key, *input.input);
    result.inference_count = 1;

    const DetectionFrame finished = detector.finish_decoded_frame(
      decoded, input.input->transform, original_image, prepared.corner_refinement);
    // finish_decoded_frame 已完成唯一一次恢复；这里只补执行档位信息。
    result = finished;
    result.inference_count = 1;
    result.executed_mode = prepared.plan.mode;
    result.requested_variant_key = prepared.plan.variant_key;
    return result;
  }

  // ---- 4. 唯一主检测入口（固定全图/单 ROI 路径）----
  // YOLO::detect_frame 内部完成：一次裁切/缩放/补边/推理，
  // 按实际尺寸生成 FrameTransform，并且**只恢复一次**坐标。
  // 这里不再做第二次 offset 或云台像素补偿。
  DetectionPlan execution_plan = prepared.plan;
  if (!execution_plan.crop &&
      (execution_plan.mode == DetectionMode::full_search ||
       execution_plan.mode == DetectionMode::periodic_full)) {
    execution_plan.crop = CropRect{0, 0, prepared.frame.original_size.width,
                                  prepared.frame.original_size.height};
  }
  result = detector.detect_frame(
    original_image, prepared.frame, execution_plan, prepared.corner_refinement);
  return result;
}

}  // namespace auto_aim::roi
