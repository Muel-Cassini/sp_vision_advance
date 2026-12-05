// M06 验收：g3_periodic_search_single_inference / g3_miss_switch_stale_reacquire
//              g3_control_frame_age_binding
//
// 核心命题：
//   - 主检测每帧至多一次预算；周期全图**替代** ROI，不叠加；
//   - 资格不允许时，旧 tracking 状态不能让计划绕过；
//   - 重捕获/失锁只按真实持续时间判定，不靠帧计数；
//   - 调度器只由真实观测提交续期观测时刻。
#include <cmath>
#include <cstdio>
#include <string>

#include "tasks/auto_aim/roi/scheduler.hpp"

namespace
{
int g_checks = 0;
int g_failures = 0;

void check(bool ok, const std::string & what)
{
  ++g_checks;
  if (!ok) {
    ++g_failures;
    std::printf("FAIL %s\n", what.c_str());
  }
}

auto_aim::core::TimePoint at_ms(std::int64_t ms)
{
  return auto_aim::core::TimePoint{std::chrono::milliseconds(ms)};
}

auto_aim::core::FrameContext make_frame(std::uint64_t id, std::int64_t ms)
{
  auto_aim::core::FrameContext f;
  f.key.stream_epoch = 1;
  f.key.frame_id = id;
  f.original_size = {1440, 1080};
  f.timing.image_time = at_ms(ms);
  f.timing.meaning = auto_aim::core::TimestampMeaning::exposure_aligned;
  f.timing.image_time_error_bound = auto_aim::core::Seconds{0.001};
  f.calibration_key = "standard3";
  f.pose.q_imubody_to_imuabs_wxyz = {1, 0, 0, 0};
  return f;
}

auto_aim::core::FrameEligibility full_eligibility()
{
  auto_aim::core::FrameEligibility e;
  e.allow_detection = true;
  e.allow_state_update = true;
  e.allow_predictive_crop = true;
  return e;
}

auto_aim::roi::RoiConfig make_config()
{
  auto_aim::roi::RoiConfig c;
  c.enabled = true;
  c.max_prior_age = auto_aim::core::Seconds{0.2};
  c.max_prediction_dt = auto_aim::core::Seconds{0.2};
  c.recover_after_miss = auto_aim::core::Seconds{0.3};
  c.global_search_interval = auto_aim::core::Seconds{1.0};
  c.padding_ratio = 0.2;
  c.min_padding_px = 10;
  c.min_crop_size = auto_aim::core::ImageSize{48, 48};
  c.max_crop_area_ratio = 0.8;
  c.min_camera_depth_m = 0.5;
  c.miss_expansion_px_per_second = 100.0;
  c.fixed_network_size = {640, 640};
  return c;
}

auto_aim::roi::SnapshotResult usable_snapshot()
{
  auto_aim::roi::SnapshotResult s;
  auto_aim::core::EstimateSnapshot estimate;
  using C = auto_aim::core::StateComponent;
  estimate.mean.values[static_cast<std::size_t>(C::center_x)] = 6.0;
  estimate.mean.values[static_cast<std::size_t>(C::yaw)] = 3.14;
  estimate.mean.values[static_cast<std::size_t>(C::radius)] = 0.35;
  for (std::size_t i = 0; i < auto_aim::core::state_dimension; ++i) {
    for (std::size_t j = 0; j < auto_aim::core::state_dimension; ++j) {
      estimate.covariance[i][j] = (i == j) ? 0.01 : 0.0;
    }
  }
  estimate.model.armor_count = 3;
  estimate.model.rules.kind = auto_aim::core::ModelKind::normal;
  estimate.model.geometry.definition_key = "synthetic_small_v1";
  estimate.state_time = at_ms(1000);
  estimate.last_accepted_observation_time = at_ms(984);
  estimate.initialization = auto_aim::core::Initialization::valid;
  s.estimate = estimate;
  s.reason = auto_aim::core::EstimateFailure::none;
  return s;
}

auto_aim::roi::RoiBoundsResult usable_bounds()
{
  auto_aim::roi::RoiBoundsResult b;
  b.crop = auto_aim::core::CropRect{500, 400, 300, 240};
  b.reason = auto_aim::roi::Reason::none;
  return b;
}

auto_aim::roi::FrameFeedback make_feedback(
  std::uint64_t frame_id, std::int64_t ms, auto_aim::roi::DetectionMode mode)
{
  auto_aim::roi::FrameFeedback f;
  f.key.stream_epoch = 1;
  f.key.frame_id = frame_id;
  f.image_time = at_ms(ms);
  f.executed_mode = mode;
  f.inference_count = 1;
  f.tracker_call_count = 1;
  return f;
}

}  // namespace

int main()
{
  using namespace auto_aim;
  using roi::DetectionMode;
  using roi::Reason;

  const auto config = make_config();

  std::printf("1) upstream keeps its own ROI semantics\n");
  {
    const auto frame = make_frame(1, 1000);
    const auto plan = roi::choose_detection_plan(
      core::ExecutionProfile::upstream_reference, frame, full_eligibility(), usable_snapshot(),
      usable_bounds(), roi::SchedulerState{}, config);

    check(
      plan.mode == DetectionMode::upstream_reference, "the upstream path keeps its own mode");
    check(!plan.crop.has_value(), "and carries no corrected-path crop");
    check(plan.inference_budget == 1, "with one inference budget");
  }

  std::printf("2) corrected + ROI disabled is the full-frame baseline\n");
  {
    auto disabled = config;
    disabled.enabled = false;

    const auto frame = make_frame(2, 1000);
    const auto plan = roi::choose_detection_plan(
      core::ExecutionProfile::corrected_baseline, frame, full_eligibility(), usable_snapshot(),
      usable_bounds(), roi::SchedulerState{}, disabled);

    check(plan.mode == DetectionMode::full_search, "the corrected baseline runs full frame");
    check(plan.reason == Reason::roi_disabled, "and says so");
    check(plan.inference_budget == 1, "with one inference");
  }

  std::printf("3) a healthy frame uses predicted ROI with one inference\n");
  {
    const auto frame = make_frame(3, 1016);
    const auto plan = roi::choose_detection_plan(
      core::ExecutionProfile::corrected_baseline, frame, full_eligibility(), usable_snapshot(),
      usable_bounds(), roi::SchedulerState{}, config);

    check(plan.mode == DetectionMode::predicted_roi, "the healthy frame uses the predicted ROI");
    check(plan.crop.has_value(), "with a concrete crop");
    check(plan.inference_budget == 1, "and exactly one inference budget");
    check(plan.network_size.width == 640, "G3 is fixed at 640");
  }

  std::printf("4) ineligibility wins over any usable prior\n");
  {
    auto eligibility = full_eligibility();
    eligibility.allow_detection = false;
    eligibility.detection_issue = core::FrameIssue::pose_unavailable;

    const auto frame = make_frame(4, 1016);
    const auto plan = roi::choose_detection_plan(
      core::ExecutionProfile::corrected_baseline, frame, eligibility, usable_snapshot(),
      usable_bounds(), roi::SchedulerState{}, config);

    check(plan.mode == DetectionMode::skip, "a bad pose frame is skipped");
    check(plan.inference_budget == 0, "with no inference budget");
  }

  std::printf("5) a duplicate frame is skipped, not re-inferred\n");
  {
    roi::SchedulerState state;
    state.last_processed = core::FrameKey{1, 5};

    const auto frame = make_frame(5, 1016);
    const auto plan = roi::choose_detection_plan(
      core::ExecutionProfile::corrected_baseline, frame, full_eligibility(), usable_snapshot(),
      usable_bounds(), state, config);

    check(plan.mode == DetectionMode::skip, "a duplicate frame is skipped");
    check(plan.reason == Reason::duplicate_frame, "and reported as duplicate_frame");
    check(plan.inference_budget == 0, "with no second inference");
  }

  std::printf("6) an out-of-order frame is skipped\n");
  {
    roi::SchedulerState state;
    state.last_processed = core::FrameKey{1, 10};

    const auto frame = make_frame(9, 1016);
    const auto plan = roi::choose_detection_plan(
      core::ExecutionProfile::corrected_baseline, frame, full_eligibility(), usable_snapshot(),
      usable_bounds(), state, config);

    check(plan.mode == DetectionMode::skip, "an older frame is skipped");
    check(plan.reason == Reason::out_of_order_frame, "and reported as out_of_order_frame");
  }

  std::printf("7) periodic full search REPLACES the ROI, never adds to it\n");
  {
    roi::SchedulerState state;
    state.last_processed = core::FrameKey{1, 10};
    state.last_global_search_time = at_ms(0);  // 距离 1016ms 已超过 1s

    const auto frame = make_frame(11, 1016);
    const auto plan = roi::choose_detection_plan(
      core::ExecutionProfile::corrected_baseline, frame, full_eligibility(), usable_snapshot(),
      usable_bounds(), state, config);

    check(plan.mode == DetectionMode::periodic_full, "a periodic full search is due");
    check(plan.reason == Reason::periodic_search_due, "and reported as such");
    check(!plan.crop.has_value(), "with NO crop, so it replaces rather than adds");
    check(plan.inference_budget == 1, "and still exactly one inference");
  }

  std::printf("8) a stale observation forces a sustained-miss full search\n");
  {
    roi::SchedulerState state;
    state.last_processed = core::FrameKey{1, 20};
    state.last_global_search_time = at_ms(900);  // 周期未到
    state.last_accepted_observation_time = at_ms(500);  // 距 1016ms 已 516ms > 300ms

    const auto frame = make_frame(21, 1016);
    const auto plan = roi::choose_detection_plan(
      core::ExecutionProfile::corrected_baseline, frame, full_eligibility(), usable_snapshot(),
      usable_bounds(), state, config);

    check(plan.mode == DetectionMode::full_search, "a sustained miss forces full frame");
    check(plan.reason == Reason::sustained_miss, "and is reported as sustained_miss");
    check(plan.inference_budget == 1, "with one inference");
  }

  std::printf("9) a missing crop falls back to full frame without a second inference\n");
  {
    roi::RoiBoundsResult no_crop;
    no_crop.reason = Reason::excessive_roi_area;

    const auto frame = make_frame(30, 1016);
    const auto plan = roi::choose_detection_plan(
      core::ExecutionProfile::corrected_baseline, frame, full_eligibility(), usable_snapshot(),
      no_crop, roi::SchedulerState{}, config);

    check(plan.mode == DetectionMode::full_search, "no crop means full frame");
    check(
      plan.reason == Reason::excessive_roi_area, "and the original reason is preserved");
    check(plan.inference_budget == 1, "with a single inference, not ROI + full");
  }

  std::printf("10) a missing snapshot falls back to full frame\n");
  {
    roi::SnapshotResult empty;
    empty.reason = core::EstimateFailure::uninitialized;

    const auto frame = make_frame(31, 1016);
    const auto plan = roi::choose_detection_plan(
      core::ExecutionProfile::corrected_baseline, frame, full_eligibility(), empty, usable_bounds(),
      roi::SchedulerState{}, config);

    check(plan.mode == DetectionMode::full_search, "no snapshot means full frame");
    check(plan.inference_budget == 1, "with one inference");
  }

  std::printf("11) a stream change restarts from full frame\n");
  {
    roi::SchedulerState state;
    state.last_processed = core::FrameKey{1, 50};  // 旧流

    auto frame = make_frame(51, 1016);
    frame.key.stream_epoch = 2;  // 新流

    const auto plan = roi::choose_detection_plan(
      core::ExecutionProfile::corrected_baseline, frame, full_eligibility(), usable_snapshot(),
      usable_bounds(), state, config);

    check(plan.mode == DetectionMode::full_search, "a stream change starts from full frame");
    check(plan.reason == Reason::stream_changed, "and says the stream changed");
  }

  std::printf("12) the scheduler only refreshes the observation time on a real commit\n");
  {
    roi::SchedulerState state;
    state.last_accepted_observation_time = at_ms(900);

    // 只做了预测，没有真实观测提交。
    auto feedback = make_feedback(60, 1016, DetectionMode::predicted_roi);
    feedback.last_accepted_observation_time.reset();

    const auto update = roi::update_scheduler(state, feedback, config);
    check(update.reason == Reason::none, "a normal frame is accepted");
    check(
      update.state.last_accepted_observation_time == at_ms(900),
      "a prediction-only frame must NOT refresh the observation time");
    check(update.state.last_processed->frame_id == 60, "but the frame is recorded as processed");
  }

  std::printf("13) a real measurement commit refreshes the observation time\n");
  {
    roi::SchedulerState state;
    state.last_accepted_observation_time = at_ms(900);

    auto feedback = make_feedback(61, 1016, DetectionMode::predicted_roi);
    feedback.last_accepted_observation_time = at_ms(1016);

    const auto update = roi::update_scheduler(state, feedback, config);
    check(update.reason == Reason::none, "the update is accepted");
    check(
      update.state.last_accepted_observation_time == at_ms(1016),
      "a real commit DOES refresh the observation time");
  }

  std::printf("14) more than one inference in a frame is rejected\n");
  {
    roi::SchedulerState state;
    auto feedback = make_feedback(62, 1016, DetectionMode::predicted_roi);
    feedback.inference_count = 2;

    const auto update = roi::update_scheduler(state, feedback, config);
    check(
      update.reason == Reason::invalid_configuration,
      "two main inferences in one frame must be rejected");
  }

  std::printf("15) a localizer inference in the G3 path is rejected\n");
  {
    roi::SchedulerState state;
    auto feedback = make_feedback(63, 1016, DetectionMode::predicted_roi);
    feedback.localizer_inference_count = 1;

    const auto update = roi::update_scheduler(state, feedback, config, 0);
    check(
      update.reason == Reason::unsupported_backend,
      "G3 must not silently run a localizer network");
  }

  std::printf("16) predicted ROI with ROI disabled is inconsistent feedback\n");
  {
    auto disabled = config;
    disabled.enabled = false;

    roi::SchedulerState state;
    auto feedback = make_feedback(64, 1016, DetectionMode::predicted_roi);

    const auto update = roi::update_scheduler(state, feedback, disabled);
    check(
      update.reason == Reason::inconsistent_feedback,
      "a crop cannot have been executed when ROI is disabled");
  }

  std::printf("17) replayed frames are rejected by the scheduler\n");
  {
    roi::SchedulerState state;
    state.last_processed = core::FrameKey{1, 70};

    auto feedback = make_feedback(70, 1016, DetectionMode::predicted_roi);
    const auto update = roi::update_scheduler(state, feedback, config);
    check(
      update.reason == Reason::duplicate_frame,
      "the same frame must not be counted twice");
  }

  std::printf("18) a full search is recorded as the global search time\n");
  {
    roi::SchedulerState state;
    state.last_global_search_time = at_ms(100);

    auto feedback = make_feedback(71, 1016, DetectionMode::periodic_full);
    const auto update = roi::update_scheduler(state, feedback, config);
    check(update.reason == Reason::none, "the update is accepted");
    check(
      update.state.last_global_search_time == at_ms(1016),
      "a periodic full search advances the global search time");
  }

  std::printf("m06_scheduler_plan: %d checks, %d failures\n", g_checks, g_failures);
  return g_failures == 0 ? 0 : 1;
}
