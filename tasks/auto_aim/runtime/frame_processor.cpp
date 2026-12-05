#include "frame_processor.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>

#include "tasks/auto_aim/aimer.hpp"
#include "tasks/auto_aim/core/time_alignment.hpp"
#include "tasks/auto_aim/roi/detection_frame.hpp"
#include "tasks/auto_aim/roi/pipeline.hpp"
#include "tasks/auto_aim/shooter.hpp"
#include "tasks/auto_aim/tracker.hpp"
#include "tasks/auto_aim/yolo.hpp"
#include "tasks/omniperception/decider.hpp"
#include "tools/logger.hpp"

namespace auto_aim::runtime
{
roi::FrameFeedback finalize_frame_feedback(
  const core::FrameContext & frame, const core::FrameEligibility & eligibility,
  const roi::DetectionPlan & plan, const DetectionExecutionCounts & detection_counts,
  const TrackingFrameResult * tracking)
{
  roi::FrameFeedback feedback;
  // 所有字段都从**本次输入**构造，绝不复制上一帧的缓存。
  feedback.key = frame.key;
  feedback.image_time = frame.timing.image_time;
  feedback.profile = plan.profile;
  feedback.state_update_permitted = eligibility.allow_state_update;

  // 执行模式来自实际执行结果，不是计划意图。
  feedback.executed_mode = plan.mode;
  feedback.skipped = plan.mode == roi::DetectionMode::skip;

  feedback.inference_count = detection_counts.main_inferences;
  feedback.localizer_inference_count = detection_counts.localizer_inferences;
  feedback.auxiliary_inference_count = detection_counts.auxiliary_inferences;

  if (tracking == nullptr) {
    // 没有调用 Tracker：计数为 0，不能借上一帧的数字。
    feedback.tracker_call_count = 0;
    feedback.formal_prediction_count = 0;
    feedback.formal_commit_count = 0;
    feedback.initialization_count = 0;
    feedback.reset_count = 0;
    feedback.raw_detection_count = 0;
    feedback.associated_count = 0;
    feedback.committed_observation_count = 0;
    feedback.found_this_frame = false;
    feedback.target_generation = 0;
    return feedback;
  }

  // Tracker 被调用恰好一次：这是本帧的事实。
  feedback.tracker_call_count = 1;
  feedback.formal_prediction_count = tracking->formal_prediction_count;

  const bool wrote = tracking->commit.state_written;
  feedback.formal_commit_count = wrote ? 1 : 0;
  feedback.initialization_count =
    (wrote && tracking->commit.kind == core::CommitKind::initialization) ? 1 : 0;
  feedback.reset_count = (wrote && tracking->commit.kind == core::CommitKind::reset) ? 1 : 0;

  feedback.raw_detection_count = tracking->quality_records.size();
  feedback.committed_observation_count = tracking->commit.consumed_observation_ids.size();
  feedback.associated_count = tracking->commit.consumed_observation_ids.size();

  // 只有初始化/测量提交才续期观测时刻；预测与拒绝不续期。
  if (
    wrote && (tracking->commit.kind == core::CommitKind::initialization ||
              tracking->commit.kind == core::CommitKind::measurement)) {
    feedback.last_accepted_observation_time = tracking->commit.last_accepted_observation_time;
  }

  feedback.found_this_frame = tracking->found_this_frame;

  if (tracking->estimate.has_value()) {
    feedback.target_generation = tracking->estimate->target_generation;
    feedback.tracker_state = tracking->estimate->tracker_state;
  } else {
    feedback.target_generation = tracking->commit.resulting_cursor.target_generation;
  }

  return feedback;
}

ProcessedFrame make_skipped_frame_result(
  const core::FrameContext & frame, const core::FrameEligibility & eligibility, roi::Reason reason)
{
  ProcessedFrame result;
  result.key = frame.key;
  result.eligibility = eligibility;

  // 跳过 Tracker 也必须返回**本帧**的反馈：帧键/时刻都是新的。
  result.feedback.key = frame.key;
  result.feedback.image_time = frame.timing.image_time;
  result.feedback.executed_mode = roi::DetectionMode::skip;
  result.feedback.skipped = true;
  result.feedback.state_update_permitted = eligibility.allow_state_update;
  result.feedback.tracker_call_count = 0;
  result.feedback.inference_count = 0;
  result.feedback.found_this_frame = false;
  result.feedback.formal_commit_count = 0;

  // 控制资格明确拒绝，不给"用上一帧目标"留口子。
  result.control.key = frame.key;
  result.control.allow_aim = false;
  result.control.allow_shoot_evaluation = false;
  result.control.has_fresh_measurement = false;
  result.control.reason = reason;
  result.control.observation_age.reset();

  // 命令必须清零，不能复用上一帧的 yaw/pitch。
  result.command = io::Command{false, false, 0, 0};

  return result;
}

struct FrameProcessor::State
{
  YOLO & detector;
  Tracker & tracker;
  Solver & solver;
  omniperception::Decider & decider;
  Aimer & aimer;
  Shooter & shooter;

  std::unique_ptr<roi::SampleCollector> samples;
  roi::SchedulerState scheduler;
  // 帧序列与资格评估的状态：由 M02 的 evaluate_frame 维护，不另写一份。
  core::FrameSequenceState sequence;
  std::uint64_t processed_frames = 0;

  // ---- G4 运行期资产：默认不准备，启用时才加载/编译/预热 ----
  roi::PreparedModelPool model_pool;
  std::vector<roi::PreparedVariant> prepared_variants;
  std::string prepared_revision;
  std::string prepared_signature;
  std::string pool_issue;
  std::uint64_t pool_attempts = 0;
  roi::ResolutionState resolution_state;
  // 上一帧**已完成**检测的真实质量证据；只允许同流/同代次使用，
  // 不能拿当前帧尚未获得的检测质量决定当前输入档位。
  std::optional<roi::ResolutionEvidence> previous_quality;
  // 上一帧结果：用于把真实的目标代次变化传成不确定性 margin，
  // 不用"默认保守"覆盖所有帧。
  std::uint64_t last_target_generation = 0;
  bool target_changed_since_last_frame = false;

  observation::PreparedKeypointLocalizer localizer;
  observation::LocalizerPreparation localizer_preparation;
  std::string localizer_asset_signature;
  std::string localizer_issue;

  State(
    YOLO & detector_, Tracker & tracker_, Solver & solver_, omniperception::Decider & decider_,
    Aimer & aimer_, Shooter & shooter_)
  : detector(detector_), tracker(tracker_), solver(solver_), decider(decider_), aimer(aimer_),
    shooter(shooter_)
  {
  }
};

FrameProcessor::FrameProcessor(
  YOLO & detector, Tracker & tracker, Solver & solver, omniperception::Decider & decider,
  Aimer & aimer, Shooter & shooter)
: state_(std::make_unique<State>(detector, tracker, solver, decider, aimer, shooter))
{
}

FrameProcessor::~FrameProcessor() = default;

namespace
{
std::string resolution_signature(const roi::ResolutionConfig & config)
{
  std::string out = config.full_search_variant_key;
  for (const auto & asset : config.variants) {
    out += "|" + asset.variant_key + ":" + asset.model_path + ":" +
           asset.semantic_weights_key + ":" + asset.output_layout_key + ":" +
           asset.definition.weights_key + ":" + asset.definition.keypoint_definition_key +
           ":" + std::to_string(asset.input_size.width) + "x" +
           std::to_string(asset.input_size.height);
    for (auto id : asset.physical_point_ids) out += ":" + std::to_string(id);
  }
  return out;
}

std::string localizer_signature(const observation::LocalizerAsset & asset)
{
  return asset.model_path + "|" + asset.output_layout_key + "|" +
         asset.definition.weights_key + "|" + asset.definition.keypoint_definition_key + "|" +
         std::to_string(asset.input_size.width) + "x" +
         std::to_string(asset.input_size.height);
}
}  // namespace

std::vector<roi::ConfigIssue> FrameProcessor::prepare_assets(const RuntimeConfig & config)
{
  std::vector<roi::ConfigIssue> issues;
  if (config.samples.enabled && config.session) {
    state_->samples = std::make_unique<roi::SampleCollector>(config.samples, *config.session);
  } else state_->samples.reset();
  // ---- 0b. G4 资产准备：只在启用时、且声明变化时执行一次 ----
  if (config.pipeline.resolution.enabled) {
    const std::string signature = resolution_signature(config.pipeline.resolution);
    if (signature != state_->prepared_signature) {
      // 资产/配置变更只允许发生在帧边界：重新准备，失败则显式记录并停用该档。
      state_->prepared_variants = state_->model_pool.prepare(config.pipeline.resolution.variants);
      state_->prepared_signature = signature;
      state_->prepared_revision = config.pipeline.revision;
      state_->resolution_state = roi::ResolutionState{};
      state_->pool_issue.clear();
      const auto issues = roi::validate_resolution_assets(
        config.pipeline.resolution, state_->prepared_variants);
      if (!issues.empty()) state_->pool_issue = issues.front().message;
    }
  }
  if (config.pipeline.localizer.enabled && config.pipeline.localizer.asset.has_value()) {
    const std::string signature = localizer_signature(*config.pipeline.localizer.asset);
    if (signature != state_->localizer_asset_signature) {
      state_->localizer_preparation =
        state_->localizer.prepare(*config.pipeline.localizer.asset);
      state_->localizer_asset_signature = signature;
      state_->localizer_issue.clear();
      const auto issues = observation::validate_localizer_assets(
        config.pipeline.localizer, state_->localizer_preparation,
        config.pipeline.corner_refinement);
      if (!issues.empty()) state_->localizer_issue = issues.front();
    }
  }

  if (!state_->pool_issue.empty()) issues.push_back({"input_schedule", state_->pool_issue});
  if (!state_->localizer_issue.empty()) issues.push_back({"local_keypoint_model", state_->localizer_issue});
  return issues;
}

ProcessedFrame FrameProcessor::process(const FrameRequest & request)
{
  const auto started = core::Clock::now();
  // ---- 0. 输入所有权：整帧只持有这一份不可变配置 ----
  if (!request.config) {
    return make_skipped_frame_result(
      request.frame, core::FrameEligibility{}, roi::Reason::invalid_configuration);
  }
  if (!request.original_image || request.original_image->empty()) {
    return make_skipped_frame_result(
      request.frame, core::FrameEligibility{}, roi::Reason::empty_image);
  }

  const RuntimeConfig & config = *request.config;
  if (state_->sequence.last_processed &&
      (state_->sequence.last_processed->stream_epoch != request.frame.key.stream_epoch ||
       (!state_->sequence.calibration_key.empty() &&
        state_->sequence.calibration_key != request.frame.calibration_key))) {
    state_->sequence = core::FrameSequenceState{};
    state_->scheduler = roi::SchedulerState{};
    state_->resolution_state = roi::ResolutionState{};
    state_->previous_quality.reset();
  }

  // ---- 0a. 流身份变化：旧档位/滞回/质量证据全部作废 ----
  // 选档历史只允许在同一 stream_epoch 内生效；迟到帧或重启后的新流
  // 不能继承旧流的 active_variant/last_switch_time。
  if (
    state_->processed_frames > 0 && state_->resolution_state.stream_epoch != 0 &&
    state_->resolution_state.stream_epoch != request.frame.key.stream_epoch) {
    state_->resolution_state = roi::ResolutionState{};
    state_->previous_quality.reset();
  }

  if ((config.pipeline.resolution.enabled &&
       (resolution_signature(config.pipeline.resolution) != state_->prepared_signature ||
        !state_->pool_issue.empty())) ||
      (config.pipeline.localizer.enabled &&
       (!config.pipeline.localizer.asset ||
        localizer_signature(*config.pipeline.localizer.asset) != state_->localizer_asset_signature ||
        !state_->localizer_issue.empty()))) {
    return make_skipped_frame_result(request.frame, {}, roi::Reason::unsupported_backend);
  }

  // ---- 1. 资格评估（M02 的正式实现）----
  // 坏姿态可以检测，但不授予状态更新/预测裁剪资格。
  const core::FrameEligibility eligibility = core::evaluate_frame(
    request.frame, state_->sequence, config.pipeline.frame_policy, request.processing_time);

  // ---- 2. 只读 ROI 准备 ----
  roi::PlanningEvidence planning;
  planning.projection_errors = config.projection_errors;
  if (config.pipeline.resolution.enabled) {
    planning.prepared_variants = state_->prepared_variants;
    planning.resolution_state = state_->resolution_state;
    if (state_->previous_quality.has_value()) {
      planning.previous_quality = *state_->previous_quality;
    }
  }
  // 真实切换/模型不匹配事件由上一帧的正式提交结果导出；没有证据就保持 false。
  planning.armor_switch_or_model_mismatch = state_->target_changed_since_last_frame;
  state_->target_changed_since_last_frame = false;

  const auto planning_started = core::Clock::now();
  roi::PreparedFrame prepared = roi::prepare_frame(
    request.frame, eligibility, state_->tracker, state_->solver, state_->scheduler,
    config.pipeline, planning);

  const auto planning_finished = core::Clock::now();
  // ---- 3. 一次主检测 ----
  roi::PreparedModelPool * pool =
    (config.pipeline.resolution.enabled && !prepared.plan.variant_key.empty())
      ? &state_->model_pool
      : nullptr;
  roi::DetectionFrame detections = roi::detect_prepared_frame(
    state_->detector, *request.original_image, prepared, pool);

  const auto detection_finished = core::Clock::now();
  DetectionExecutionCounts counts;
  counts.main_inferences = detections.inference_count;

  // 检测计划为 skip → 本帧到此为止，但反馈仍是本帧的。
  if (detections.executed_mode == roi::DetectionMode::skip) {
    ProcessedFrame result = make_skipped_frame_result(
      request.frame, prepared.eligibility, detections.reason);
    result.feedback.inference_count = detections.inference_count;
    result.feedback.profile = config.pipeline.profile;
    if (config.samples.enabled) {
      roi::DebugRecord record;
      record.frame = request.frame;
      record.profile = config.pipeline.profile;
      record.eligibility = prepared.eligibility;
      record.weights_key = state_->detector.roi_capabilities().definition.weights_key;
      record.configuration_revision = config.pipeline.revision;
      record.session_key = config.session ? config.session->session_key : "";
      record.plan = prepared.plan;
      record.plan.mode = detections.executed_mode;
      record.plan.reason = detections.reason;
      record.feedback = result.feedback;
      record.image_age = request.processing_time + (core::Clock::now()-started) - request.frame.timing.image_time;
      record.timings.total = core::Clock::now()-started;
      result.debug = record;
      if (state_->samples) state_->samples->consider(*request.original_image, detections, record);
    }
    return result;
  }

  // ---- 3b. G4 局部定位：显式预算；失败保留原证据，不制造定位成功 ----
  if (
    config.pipeline.localizer.enabled && detections.evidence.has_value() &&
    state_->localizer_issue.empty() &&
    config.pipeline.localizer.maximum_inferences_per_frame.has_value()) {
    const unsigned int budget = *config.pipeline.localizer.maximum_inferences_per_frame;
    observation::LocalizationResult refined =
      state_->localizer.refine(*request.original_image, *detections.evidence, budget);
    detections.localizer_inference_count = refined.inference_count;
    counts.localizer_inferences = refined.inference_count;
    if (refined.inference_count > 0 && !refined.detections.detections.empty()) {
      detections.evidence = refined.detections;
      // 最终角点来自 Decider 过滤后的 Armor；定位成功后必须把同一 ID 的角点同步，
      // 否则精修结果不会进入 PnP。中心、框、归一化坐标也必须来自**同一份精修结果**，
      // 不能留下“点已更新、框和中心仍是旧检测”的混用几何。
      const double original_width = request.frame.original_size.width > 0
                                      ? static_cast<double>(request.frame.original_size.width)
                                      : static_cast<double>(request.original_image->cols);
      const double original_height = request.frame.original_size.height > 0
                                       ? static_cast<double>(request.frame.original_size.height)
                                       : static_cast<double>(request.original_image->rows);
      for (auto & armor : detections.armors) {
        if (!armor.observation_id.has_value()) continue;
        for (const auto & detection : refined.detections.detections) {
          if (detection.id != *armor.observation_id) continue;
          // 只有真正完成局部定位（带逐观测输入变换）的结果才允许改写 Armor；
          // 整批拒绝时 refine 会回滚成原证据，不能把“未精修”当成精修结果同步。
          if (!detection.input_transform.has_value()) break;
          if (armor.points.size() != 4) break;
          const auto & corners = detection.geometry.corners;
          for (std::size_t i = 0; i < 4; ++i) {
            armor.points[i] = cv::Point2f{
              static_cast<float>(corners[i].x), static_cast<float>(corners[i].y)};
          }
          // Armor.center 的语义是与角点一致的中心（四点均值），不是旧检测框中心。
          double cx = 0.0, cy = 0.0;
          for (const auto & point : armor.points) {
            cx += point.x;
            cy += point.y;
          }
          cx /= 4.0;
          cy /= 4.0;
          armor.center = cv::Point2f{static_cast<float>(cx), static_cast<float>(cy)};
          const auto & box = detection.geometry.box;
          armor.box = cv::Rect(
            cvRound(box.x), cvRound(box.y), cvRound(box.width), cvRound(box.height));
          if (original_width > 0 && original_height > 0) {
            armor.center_norm = cv::Point2f{
              static_cast<float>(cx / original_width),
              static_cast<float>(cy / original_height)};
          }
          break;
        }
      }
    }
  }

  const auto localization_finished = core::Clock::now();
  // ---- 4. 原业务过滤（Decider）：保留既有优先级/敌我/重复剔除 ----
  // 只做过滤与排序，不重新实现任何业务规则。
  std::list<Armor> armors = std::move(detections.armors);
  state_->decider.armor_filter(armors);
  state_->decider.set_priority(armors);
  detections.armors = armors; // preserve detector outcome for sampling after move

  // ---- 5. 一次 track_frame ----
  observation::ImageDetections evidence;
  if (detections.evidence.has_value()) {
    evidence = *detections.evidence;
  } else {
    evidence.key = request.frame.key;
    evidence.definition = config.pipeline.geometry.catalog.definitions.empty()
                            ? core::ObservationDefinition{}
                            : config.pipeline.geometry.catalog.definitions.front()
                                .compatible_observation;
  }

  TrackingFrameResult tracking;
  if (prepared.eligibility.allow_state_update) tracking = state_->tracker.track_frame(
    armors, request.frame, prepared.eligibility, evidence, config.pipeline.association,
    config.pipeline.geometry, config.initialization, config.pipeline.noise, detections.transform
                                                                              ? *detections.transform
                                                                              : roi::FrameTransform{});

  const auto tracking_finished = core::Clock::now();
  // ---- 5b. 选档状态与证据：只接受本帧真实完成的决策 ----
  if (
    config.pipeline.resolution.enabled && prepared.resolution.has_value() &&
    prepared.resolution->reason == roi::Reason::none &&
    !prepared.resolution->variant_key.empty()) {
    const std::string & chosen = prepared.resolution->variant_key;
    const std::uint64_t generation =
      prepared.projection.candidates.empty()
        ? state_->resolution_state.target_generation
        : prepared.prediction.estimate->target_generation;

    // 目标代次/流变化必须清空保持与滞回历史，不能把旧目标的
    // active_variant_key/last_switch_time 带到新目标上。
    const bool identity_changed =
      (state_->resolution_state.stream_epoch != 0 &&
       state_->resolution_state.stream_epoch != request.frame.key.stream_epoch) ||
      (state_->resolution_state.target_generation != 0 &&
       state_->resolution_state.target_generation != generation);

    if (identity_changed) {
      state_->resolution_state = roi::ResolutionState{};
      state_->previous_quality.reset();
    }
    if (identity_changed || state_->resolution_state.active_variant_key != chosen) {
      // 新目标/新流的首个档位是重新建立历史，不是“延续旧档位”。
      state_->resolution_state.last_switch_time = request.frame.timing.image_time;
    }
    state_->resolution_state.active_variant_key = chosen;
    state_->resolution_state.stream_epoch = request.frame.key.stream_epoch;
    state_->resolution_state.target_generation = generation;
  }

  // ---- 5c. 保存本帧已完成的真实质量证据，供下一帧选档使用 ----
  // 只接受带显式独立标定协方差、且已完成检测的观测；没有证据就保持缺失，
  // 不用 confidence 或上一帧缓存伪造定位误差。
  if (config.pipeline.resolution.enabled) {
    double maximum_error_px = 0.0;
    std::string evidence_key;
    bool has_error = false;
    if (detections.evidence.has_value()) {
      for (const auto & detection : detections.evidence->detections) {
        if (detection.quality.error_calibration_key.empty()) continue;
        for (const auto & covariance : detection.quality.calibrated_covariances) {
          if (!covariance.has_value()) continue;
          const double variance =
            std::max((*covariance)[0][0], (*covariance)[1][1]);
          if (!std::isfinite(variance) || variance < 0.0) continue;
          maximum_error_px = std::max(maximum_error_px, std::sqrt(variance));
          evidence_key = detection.quality.error_calibration_key;
          has_error = true;
        }
      }
    }
    if (has_error) {
      roi::ResolutionEvidence evidence;
      evidence.key = request.frame.key;
      evidence.observation_time = request.frame.timing.image_time;
      evidence.target_generation = tracking.estimate.has_value()
                                     ? tracking.estimate->target_generation
                                     : state_->resolution_state.target_generation;
      evidence.localization_error_original_px = maximum_error_px;
      evidence.quality_evidence_key = evidence_key;
      state_->previous_quality = evidence;
    } else {
      // 缺失项保持未知，不用旧值顶替。
      state_->previous_quality.reset();
    }
  } else {
    state_->previous_quality.reset();
  }

  // ---- 6. 本帧反馈 ----
  roi::FrameFeedback feedback = finalize_frame_feedback(
    request.frame, prepared.eligibility, prepared.plan, counts,
    prepared.eligibility.allow_state_update ? &tracking : nullptr);

  // 目标代次变化：下一次 ROI 准备必须加独立切换 margin。
  if (tracking.estimate.has_value()) {
    if (
      state_->processed_frames > 0 && state_->last_target_generation != 0 &&
      state_->last_target_generation != tracking.estimate->target_generation) {
      state_->target_changed_since_last_frame = true;
    }
    state_->last_target_generation = tracking.estimate->target_generation;
  } else if (tracking.commit.kind == core::CommitKind::reset) {
    state_->target_changed_since_last_frame = true;
    state_->last_target_generation = 0;
  }

  // ---- 7. 调度器推进 ----
  const roi::SchedulerUpdate update =
    roi::update_scheduler(state_->scheduler, feedback, config.pipeline.roi,
      config.pipeline.localizer.enabled ?
        config.pipeline.localizer.maximum_inferences_per_frame.value_or(0) : 0);
  feedback.scheduler_issue = update.reason;
  if (update.reason == roi::Reason::none) {
    state_->scheduler = update.state;
  } else {
    tools::logger()->warn("[FrameProcessor] scheduler rejected frame {}: {}",
      request.frame.key.frame_id, static_cast<int>(update.reason));
  }

  // ---- 8. 控制资格与命令 ----
  ControlInput control_input;
  control_input.frame = request.frame;
  control_input.eligibility = prepared.eligibility;
  control_input.feedback = feedback;
  control_input.estimate = tracking.estimate;
  control_input.output_time = request.processing_time + (core::Clock::now() - started);

  ProcessedFrame result;
  result.key = request.frame.key;
  result.eligibility = prepared.eligibility;
  result.feedback = feedback;
  result.estimate = tracking.estimate;
  result.armors = armors;
  if (tracking.targets) result.targets = *tracking.targets;
  result.control = evaluate_control_input(control_input, config.pipeline.geometry, config.control);

  if (result.control.allow_aim && tracking.targets) {
    // 传独立副本：Aimer 的预测不写 Tracker。
    result.command = evaluate_and_gate_control(
      state_->aimer, state_->shooter, *tracking.targets, control_input, result.control,
      request.control_environment);
  } else {
    result.command = io::Command{false, false, 0, 0};
  }

  control_input.output_time = request.processing_time + (core::Clock::now() - started);
  result.control = evaluate_control_input(control_input, config.pipeline.geometry, config.control);
  if (!result.control.allow_aim) result.command = {false, false, 0, 0};
  if (!result.control.allow_shoot_evaluation) result.command.shoot = false;

  // ---- 9. 调试图（可选）----
  if (config.samples.enabled) {
    roi::DebugRecord record;
    record.frame = request.frame;
    record.eligibility = prepared.eligibility;
    record.profile = prepared.plan.profile;
    record.weights_key = evidence.definition.weights_key;
    record.baseline_revision = config.pipeline.revision;
    record.roi_revision = config.pipeline.revision;
    record.association_revision = config.pipeline.revision;
    record.geometry_use = config.pipeline.geometry.use;
    record.geometry_policy = config.pipeline.geometry.policy;
    record.corner_refinement = config.pipeline.corner_refinement;
    record.session_key = config.session ? config.session->session_key : "";
    record.image_age = control_input.output_time - request.frame.timing.image_time;
    record.observation_age = result.control.observation_age;
    record.control_output_observation_age = result.control.observation_age;
    if (prepared.snapshot.estimate)
      record.prior_age = request.frame.timing.image_time - prepared.snapshot.estimate->state_time;
    record.quality_records = tracking.quality_records;
    record.noise_decisions = tracking.noise_decisions;
    record.geometry_resolutions = tracking.geometry_resolutions;
    record.rejected_observations = tracking.rejected_observations;
    record.prior_innovations = tracking.prior_innovations;
    record.uncertainty = prepared.uncertainty;
    record.resolution = prepared.resolution;
    record.timings.prediction_projection = planning_finished - planning_started;
    // Backend preprocessing/inference/restore are timed as one combined stage.
    record.timings.detection_total = detection_finished - planning_finished;
    record.timings.localization = localization_finished - detection_finished;
    record.timings.tracker = tracking_finished - localization_finished;
    record.timings.pnp = tracking.pnp_time;
    record.timings.association = tracking.association_time;
    record.timings.state_commit = tracking.commit_time;
    record.timings.aimer_shooter = core::Clock::now() - tracking_finished;
    record.timings.total = core::Clock::now() - started;
    record.configuration_revision = config.pipeline.revision;
    record.geometry_catalog_revision = config.pipeline.geometry.catalog.revision;
    record.plan = prepared.plan;
    record.transform = detections.transform;
    record.commit = tracking.commit;
    record.feedback = feedback;
    // 几何解析结果由 M04 的 resolve_geometry 在生产链中产生；
    // 这里没有保存该结果，就不填一个看起来"已解析"的空列表。
    result.debug = record;
    if (state_->samples) state_->samples->consider(*request.original_image, detections, record);
  }

  // 成功处理后才推进序列状态，避免坏帧污染"上一帧"。
  state_->sequence.last_processed = request.frame.key;
  state_->sequence.last_image_time = request.frame.timing.image_time;
  state_->sequence.calibration_key = request.frame.calibration_key;

  ++state_->processed_frames;
  return result;
}

void FrameProcessor::flush_samples() { if (state_->samples) state_->samples->flush(); }
roi::SampleStatistics FrameProcessor::sample_statistics() const {
  return state_->samples ? state_->samples->statistics() : roi::SampleStatistics{};
}

}  // namespace auto_aim::runtime
