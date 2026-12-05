// M08+M09 集成验收：g4_runtime_pipeline_integration
//
// 命题：ROI 扩张与选档不能只算出一个诊断值，必须真的进入本帧计划。
//   - 关闭（默认）时：bounds/plan 与固定 ROI 完全一致，不选档；
//   - 开启 uncertainty 时：expand_uncertain_bounds 的结果就是 prepared.bounds；
//   - 开启 resolution 时：decision 的 variant/network_size 写入 prepared.plan；
//   - 不确定性失败（不定 P）时回退全图，不用被截断的小框冒充安全；
//   - ROI 扩张后分辨率重新评估（用扩张后的 bounds，而不是扩张前）。
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <string>
#include <unistd.h>

#include <yaml-cpp/yaml.h>

#include "m08_test_support.hpp"
#include "tasks/auto_aim/roi/pipeline.hpp"
#include "tasks/auto_aim/tracker.hpp"
#include "tasks/auto_aim/yolo.hpp"
#include "tasks/auto_aim/runtime/frame_processor.hpp"
#include "tasks/auto_aim/aimer.hpp"
#include "tasks/auto_aim/shooter.hpp"
#include "tasks/omniperception/decider.hpp"

using namespace auto_aim;
using namespace m08_test;

bool same_crop(const std::optional<core::CropRect> & a, const std::optional<core::CropRect> & b)
{
  if (!a.has_value() || !b.has_value()) return a.has_value() == b.has_value();
  return a->x == b->x && a->y == b->y && a->width == b->width && a->height == b->height;
}

roi::PipelineConfig make_pipeline_config()
{
  roi::PipelineConfig config;
  config.revision = "integration_rev_1";
  config.profile = core::ExecutionProfile::corrected_baseline;
  config.roi = make_roi_config();
  config.uncertainty = make_uncertainty_config();
  config.geometry.use = core::GeometryUse::legacy_compatibility_experiment;
  config.geometry.policy = core::GeometryPolicy::allow_legacy_reference;
  config.geometry.catalog.revision = "catalog_rev_1";
  config.geometry.catalog.definitions = {synthetic_geometry()};
  config.corner_refinement = observation::CornerRefinementPolicy::detector_only;
  return config;
}

roi::ModelVariantAsset make_asset(const std::string & key, int size)
{
  roi::ModelVariantAsset asset;
  asset.variant_key = key;
  asset.model_path = "/synthetic_test_asset/" + key + ".xml";
  asset.semantic_weights_key = "synthetic_weights_v1";
  asset.output_layout_key = "yolo11_anchors_v1";
  asset.definition.weights_key = "synthetic_weights_v1";
  asset.definition.keypoint_definition_key = "synthetic_corners_tl_tr_bl_br_v1";
  asset.input_size = core::ImageSize{size, size};
  return asset;
}

roi::PreparedVariant prepared_from(const roi::ModelVariantAsset & asset)
{
  roi::PreparedVariant prepared;
  prepared.asset = asset;
  prepared.actual_input_shape = {1, asset.input_size.height, asset.input_size.width, 3};
  prepared.actual_output_shapes = {{1, 50, 8400}};
  prepared.compiled = true;
  prepared.warmed_up = true;
  prepared.decoder_verified = true;
  return prepared;
}

roi::SchedulerState enabled_scheduler()
{
  roi::SchedulerState state;
  state.last_processed = core::FrameKey{1, 9};
  state.last_global_search_time = core::TimePoint{std::chrono::milliseconds(900)};
  return state;
}

namespace auto_aim
{
struct TargetTransactionProbe
{
  static core::CommitReceipt commit_initial(
    Target & target, const observation::InitializationCandidate & candidate)
  {
    return target.commit_initial_estimate(candidate);
  }
};

struct TrackerSnapshotProbe
{
  // 把真实 Target 放进 Tracker：只读快照路径与生产完全相同，
  // 区别只是状态由事务提交而不是由相机/模型产生。
  static void install(Tracker & tracker, Target target) { tracker.target_ = std::move(target); tracker.state_ = "tracking"; }
};
}  // namespace auto_aim

auto_aim::Tracker make_tracker_with(
  auto_aim::Solver & solver, const auto_aim::core::EstimateSnapshot & snapshot)
{
  auto_aim::Tracker tracker(
    std::string(M08_REPOSITORY_ROOT) + "/configs/standard3.yaml", solver);

  auto_aim::Target target;
  auto_aim::observation::InitializationCandidate candidate;
  candidate.transaction.kind = auto_aim::core::CommitKind::initialization;
  candidate.transaction.key = snapshot.source_frame;
  if (candidate.transaction.key.stream_epoch == 0) candidate.transaction.key = {1, 1};
  candidate.transaction.image_time = snapshot.state_time;
  candidate.transaction.expected.state_revision = 0;
  candidate.transaction.expected.target_generation = 0;
  candidate.transaction.calibration_key = snapshot.calibration_key;
  candidate.transaction.geometry_catalog_revision = snapshot.model.geometry_catalog_revision;
  candidate.estimate = snapshot;
  candidate.estimate.source_frame = candidate.transaction.key;
  candidate.consumed_observation_ids = {1};
  if (auto_aim::TargetTransactionProbe::commit_initial(target, candidate).state_written) {
    auto_aim::TrackerSnapshotProbe::install(tracker, std::move(target));
  }
  return tracker;
}

int main()
{
  Solver solver(solver_config_path());
  const auto frame = make_frame(10);
  const auto snapshot = make_snapshot();
  const auto errors = make_empty_budget();
  const auto scheduler = enabled_scheduler();

  // ---- 1. 默认关闭：固定 ROI + 不选档 ----
  {
    auto config = make_pipeline_config();
    config.uncertainty.enabled = false;
    config.resolution.enabled = false;

    roi::PlanningEvidence planning;
    planning.projection_errors = errors;
    const auto prepared =
      roi::prepare_frame(frame, core::FrameEligibility{true, true, true}, make_tracker_with(solver, snapshot), solver, scheduler,
                         config, planning);

    check(
      prepared.uncertainty.has_value() == false,
      "disabled uncertainty is not assessed at all");
    check(prepared.resolution.has_value() == false, "disabled resolution chooses no variant");
    check(prepared.plan.variant_key.empty(), "the default plan requests no G4 variant");
    check(
      prepared.plan.network_size.width == config.roi.fixed_network_size.width,
      "the default plan keeps the fixed network size");
  }

  // ---- 2. 开启不确定性：扩张必须成为本帧 bounds ----
  {
    auto config = make_pipeline_config();
    config.uncertainty.enabled = true;
    config.resolution.enabled = false;

    roi::PlanningEvidence planning;
    planning.projection_errors = errors;
    const auto eligible = core::FrameEligibility{true, true, true};
    const auto prepared =
      roi::prepare_frame(frame, eligible, make_tracker_with(solver, snapshot), solver, scheduler,
                         config, planning);

    check(prepared.uncertainty.has_value(), "enabled uncertainty is assessed");
    check(
      prepared.uncertainty->reason == roi::Reason::none,
      "the conservative assessment succeeds for a valid estimate");

    // 独立算一份"扩张前"的 bounds 做对照：证明 prepared.bounds 确实被扩张。
    const auto projection =
      roi::project_candidate_armors(snapshot, solver, frame, config.roi);
    const auto base = roi::build_roi_bounds(
      projection, frame, core::Seconds{0}, config.roi);
    check(base.crop.has_value(), "the un-expanded base ROI exists");
    check(prepared.bounds.crop.has_value(), "the expanded ROI exists");
    if (base.crop.has_value() && prepared.bounds.crop.has_value()) {
      check(
        prepared.bounds.crop->width >= base.crop->width &&
          prepared.bounds.crop->height >= base.crop->height,
        "the conservative margin really enlarges the plan bounds");
      check(
        !same_crop(prepared.bounds.crop, base.crop),
        "the plan no longer uses the un-expanded bounds");
    }
  }

  // ---- 3. 开启选档：decision 必须写进 plan ----
  {
    auto config = make_pipeline_config();
    config.uncertainty.enabled = false;
    config.resolution.enabled = true;
    config.resolution.variants = {make_asset("small320", 320), make_asset("full640", 640)};
    config.resolution.full_search_variant_key = "full640";
    config.resolution.minimum_feature_span_network_px = 40.0;
    config.resolution.minimum_hold_time = core::Seconds{0.2};
    config.resolution.maximum_quality_age = core::Seconds{0.2};
    config.resolution.switch_hysteresis_ratio = 0.1;

    roi::PlanningEvidence planning;
    planning.projection_errors = errors;
    planning.prepared_variants = {
      prepared_from(config.resolution.variants[0]),
      prepared_from(config.resolution.variants[1])};

    const auto prepared =
      roi::prepare_frame(frame, core::FrameEligibility{true, true, true}, make_tracker_with(solver, snapshot), solver, scheduler,
                         config, planning);

    check(prepared.resolution.has_value(), "resolution produces a decision");
    check(
      prepared.resolution->reason == roi::Reason::none,
      "the decision is valid for prepared compatible assets");
    check(
      prepared.plan.variant_key == prepared.resolution->variant_key,
      "the chosen variant is written into the detection plan");
    check(
      prepared.plan.network_size.width == prepared.resolution->network_size.width &&
        prepared.plan.network_size.height == prepared.resolution->network_size.height,
      "the chosen network size is written into the detection plan");
  }

  // ---- 3b. 选档结果必须真的驱动一次真实模型推理 ----
  // 不是只检查 plan 字段：用 assets/yolov5.xml 准备真实实例，再走
  // detect_prepared_frame 的 G4 分支；黑图不证明精度，只证明所选实例被使用。
  {
    auto config = make_pipeline_config();
    config.uncertainty.enabled = false;
    config.resolution.enabled = true;
    auto real_asset = make_asset("real_full640", 640);
    real_asset.model_path = std::string(M08_REPOSITORY_ROOT) + "/assets/yolov5.xml";
    real_asset.output_layout_key = "yolov5_anchors_v1";
    real_asset.semantic_weights_key = "legacy_yolov5_weights";
    real_asset.definition.weights_key = "legacy_yolov5_weights";
    real_asset.definition.keypoint_definition_key = "yolov5_four_keypoints_v1";
    config.resolution.variants = {real_asset};
    config.resolution.full_search_variant_key = "real_full640";
    config.resolution.minimum_feature_span_network_px = 40.0;
    config.resolution.minimum_hold_time = core::Seconds{0.2};
    config.resolution.maximum_quality_age = core::Seconds{0.2};

    roi::PreparedModelPool pool;
    const auto prepared_variants = pool.prepare(config.resolution.variants);
    check(
      prepared_variants.size() == 1 && prepared_variants[0].compiled &&
        prepared_variants[0].warmed_up && prepared_variants[0].decoder_verified,
      "the real 640 model is compiled, warmed up and decoder-verified");

    roi::PlanningEvidence planning;
    planning.projection_errors = errors;
    planning.prepared_variants = prepared_variants;
    const auto prepared = roi::prepare_frame(
      frame, core::FrameEligibility{true, true, true}, make_tracker_with(solver, snapshot), solver,
      scheduler, config, planning);
    check(
      prepared.plan.variant_key == "real_full640",
      "the real prepared variant is written into the detection plan");

    // 本机没有 OpenVINO GPU 插件：为测试生成一份 device=CPU 的临时配置，
    // 不修改仓库配置，也不假装 GPU 可用。
    const std::string root = M08_REPOSITORY_ROOT;
    const auto base_config = YAML::LoadFile(root + "/configs/standard3.yaml");
    YAML::Node cpu_config = base_config;
    cpu_config["device"] = "CPU";
    cpu_config["yolov5_model_path"] = root + "/assets/yolov5.xml";
    cpu_config["classify_model"] = root + "/assets/tiny_resnet.onnx";
    const std::string config_path =
      (std::filesystem::temp_directory_path() /
       ("sp_vision_predictive_roi_integration_" + std::to_string(::getpid()) + ".yaml"))
        .string();
    {
      std::ofstream out(config_path);
      out << cpu_config;
    }
    auto_aim::YOLO detector(config_path, false);
    const cv::Mat image(1080, 1440, CV_8UC3, cv::Scalar(0, 0, 0));
    const auto detection =
      roi::detect_prepared_frame(detector, image, prepared, &pool);
    check(detection.inference_count == 1, "the selected G4 variant performs exactly one inference");
    check(
      detection.requested_variant_key == "real_full640",
      "the executed variant is the one selected into the plan");
    check(
      detection.executed_mode == prepared.plan.mode,
      "the real detection executes the planned mode, not a different fallback");
    check(
      detection.key.frame_id == frame.key.frame_id,
      "the detection result keeps this frame's key");

    // Exercise the actual central processor on C and R, including the real CPU
    // inference, original business filter and exactly one Tracker transaction.
    omniperception::Decider decider(root + "/configs/sentry.yaml");
    Aimer aimer(config_path);
    Shooter shooter(config_path);
    for (bool use_pool : {false, true}) for (bool roi_enabled : {false, true}) {
      auto runtime_tracker = make_tracker_with(solver, snapshot);
      runtime::FrameProcessor processor(detector, runtime_tracker, solver, decider, aimer, shooter);
      auto runtime_config = std::make_shared<runtime::RuntimeConfig>();
      runtime_config->pipeline = config;
      runtime_config->pipeline.roi.enabled = roi_enabled;
      runtime_config->pipeline.resolution.enabled = use_pool;
      runtime::FrameRequest request;
      request.frame = frame;
      request.frame.timing.clock_mapping_key = "synthetic_test_mapping";
      request.original_image = std::make_shared<cv::Mat>(image);
      request.processing_time = frame.timing.image_time;
      request.config = runtime_config;
      if (use_pool) {
        const auto unprepared = processor.process(request);
        check(unprepared.feedback.inference_count == 0 && unprepared.feedback.skipped,
          "an unprepared pool cannot compile or run hidden warm-up in a frame");
      }
      check(processor.prepare_assets(*runtime_config).empty(),
        "C/R runtime assets are compiled and warmed before any frame is processed");
      const auto output = processor.process(request);
      std::printf("processor roi=%d mode=%d infer=%u tracker=%u control_reason=%d\n", roi_enabled, int(output.feedback.executed_mode), output.feedback.inference_count, output.feedback.tracker_call_count, int(output.control.reason));
      check(output.feedback.inference_count == 1, "C/R processor executes exactly one main inference");
      check(output.feedback.tracker_call_count == 1, "C/R processor invokes the real Tracker once");
      check(output.feedback.formal_prediction_count == 1, "C/R processor predicts exactly once");
      check(output.feedback.formal_commit_count <= 1, "C/R processor never double commits");
      check(!output.command.shoot, "black image cannot grant a fresh shooting permission");
      const auto duplicate = processor.process(request);
      check(duplicate.feedback.inference_count == 0 && duplicate.feedback.tracker_call_count == 0,
        "duplicate frame performs no inference or tracker work");
    }
    std::filesystem::remove(config_path);
  }

  // ---- 4. 选档 + 不确定性：用扩张后的 bounds 做分辨率决策 ----
  {
    auto config = make_pipeline_config();
    config.uncertainty.enabled = true;
    config.resolution.enabled = true;
    config.resolution.variants = {make_asset("small320", 320), make_asset("full640", 640)};
    config.resolution.full_search_variant_key = "full640";
    config.resolution.minimum_feature_span_network_px = 40.0;
    config.resolution.minimum_hold_time = core::Seconds{0.2};
    config.resolution.maximum_quality_age = core::Seconds{0.2};

    auto tracker = make_tracker_with(solver, snapshot);
    roi::PlanningEvidence planning;
    planning.projection_errors = errors;
    planning.prepared_variants = {
      prepared_from(config.resolution.variants[0]),
      prepared_from(config.resolution.variants[1])};

    const auto prepared =
      roi::prepare_frame(frame, core::FrameEligibility{true, true, true}, tracker, solver, scheduler, config,
                         planning);

    check(prepared.uncertainty.has_value(), "both features can be enabled together");
    check(prepared.resolution.has_value(), "resolution runs after expansion");
    check(
      same_crop(prepared.resolution->bounds.crop, prepared.bounds.crop),
      "the resolution decision sees the expanded bounds, not the raw ones");
  }

  // ---- 5. 非法状态 P：不产生可用包络，回退全图 ----
  {
    auto config = make_pipeline_config();
    config.uncertainty.enabled = true;
    config.resolution.enabled = false;

    auto broken = snapshot;
    // 正对角但负特征值：必须以 invalid_target 拒绝，而不是算出"小 margin"。
    broken.covariance[0][1] = broken.covariance[1][0] = 3.0;
    auto tracker = make_tracker_with(solver, broken);

    roi::PlanningEvidence planning;
    planning.projection_errors = errors;
    const auto prepared =
      roi::prepare_frame(frame, core::FrameEligibility{true, true, true}, tracker, solver, scheduler, config,
                         planning);

    check(
      !prepared.uncertainty.has_value() ||
        prepared.uncertainty->reason == roi::Reason::invalid_target,
      "an indefinite state covariance is rejected by the assessment path");
    check(
      !prepared.bounds.crop.has_value(),
      "no crop survives an invalid uncertainty envelope (full-frame fallback)");
  }

  std::printf(
    "g4_runtime_pipeline_integration: %d checks, %d failures\n", checks(), failures());
  return failures() == 0 ? 0 : 1;
}
