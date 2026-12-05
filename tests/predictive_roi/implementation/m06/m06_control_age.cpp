// M06 验收：g3_control_frame_age_binding
//
// 核心命题：
//   - 复用上一帧反馈是禁止的：帧键必须与输入帧完全一致；
//   - 观测年龄必须来自**真实**观测时刻（984ms），不是状态时刻（1000ms）；
//   - 没有状态/没有观测的帧不允许瞄准，短漏检沿用预测需要显式策略；
//   - 权限必须绑定到本帧，不能借用其它帧的许可。
#include <cmath>
#include <cstdio>
#include <string>

#include "tasks/auto_aim/runtime/control.hpp"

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

void check_close(double a, double b, double tol, const std::string & what)
{
  ++g_checks;
  if (!(std::abs(a - b) <= tol)) {
    ++g_failures;
    std::printf("FAIL %s (got %.10g expected %.10g)\n", what.c_str(), a, b);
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
  f.pose.quality = auto_aim::core::PoseQuality::verified;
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

auto_aim::core::EstimateSnapshot make_estimate(
  std::int64_t state_ms, std::int64_t observation_ms)
{
  auto_aim::core::EstimateSnapshot s;
  using C = auto_aim::core::StateComponent;
  s.mean.values[static_cast<std::size_t>(C::center_x)] = 6.0;
  s.mean.values[static_cast<std::size_t>(C::yaw)] = 3.14159;
  s.mean.values[static_cast<std::size_t>(C::radius)] = 0.35;
  for (std::size_t i = 0; i < auto_aim::core::state_dimension; ++i) {
    for (std::size_t j = 0; j < auto_aim::core::state_dimension; ++j) {
      s.covariance[i][j] = (i == j) ? 0.01 : 0.0;
    }
  }
  s.model.armor_count = 3;
  s.model.rules.kind = auto_aim::core::ModelKind::normal;
  s.model.geometry.definition_key = "synthetic_small_v1";
  s.state_time = at_ms(state_ms);
  s.last_accepted_observation_time = at_ms(observation_ms);
  s.initialization = auto_aim::core::Initialization::valid;
  s.calibration_key = "standard3";
  return s;
}

auto_aim::roi::FrameFeedback make_feedback(
  std::uint64_t frame_id, std::int64_t ms, bool committed)
{
  auto_aim::roi::FrameFeedback f;
  f.key.stream_epoch = 1;
  f.key.frame_id = frame_id;
  f.image_time = at_ms(ms);
  f.executed_mode = auto_aim::roi::DetectionMode::predicted_roi;
  f.inference_count = 1;
  f.tracker_call_count = 1;
  f.target_generation = 1;
  f.formal_commit_count = committed ? 1 : 0;
  f.formal_prediction_count = committed ? 0 : 1;
  if (committed) f.last_accepted_observation_time = at_ms(ms);
  return f;
}

auto_aim::core::GeometryContext make_geometry()
{
  auto_aim::core::GeometryContext g;
  g.policy = auto_aim::core::GeometryPolicy::require_confirmed;
  g.use = auto_aim::core::GeometryUse::deployment;
  g.catalog.revision = "catalog_rev_1";
  auto_aim::core::ArmorGeometry d;
  d.definition_key = "synthetic_small_v1";
  d.evidence = auto_aim::core::GeometryEvidence::confirmed;
  d.pitch_rad = 15.0 * 3.14159265358979323846 / 180.0;
  d.compatible_observation.weights_key = "w";
  d.compatible_observation.keypoint_definition_key = "k";
  g.catalog.definitions = {d};
  return g;
}

auto_aim::runtime::ControlInput make_input(std::uint64_t id, std::int64_t ms, bool committed)
{
  auto_aim::runtime::ControlInput in;
  in.frame = make_frame(id, ms);
  in.eligibility = full_eligibility();
  in.feedback = make_feedback(id, ms, committed);
  in.estimate = make_estimate(ms, committed ? ms : 984);
  in.estimate->source_frame = in.frame.key;
  in.estimate->target_generation = 1;
  in.estimate->model.geometry_catalog_revision = "catalog_rev_1";
  return in;
}

}  // namespace

int main()
{
  using namespace auto_aim;
  namespace rt = auto_aim::runtime;

  const auto geometry = make_geometry();
  const rt::ControlPolicy default_policy;

  std::printf("1) the 1000/984/1016 example yields a 32ms observation age\n");
  {
    const auto input = make_input(1, 1016, /*committed=*/false);
    const auto permission = rt::evaluate_control_input(input, geometry, default_policy);

    check(!permission.allow_aim, "default policy denies prediction-only aiming");
    check(!permission.allow_shoot_evaluation, "prediction-only state cannot authorize shooting");
    check(permission.observation_age.has_value(), "the observation age is reported");
    if (permission.observation_age.has_value()) {
      // 关键：32ms = 1016 - 984（真实观测），不是 16ms（1016 - 1000）。
      check_close(
        permission.observation_age->count(), 0.032, 1e-9,
        "the age is measured from the REAL observation time");
      check_close(
        core::Seconds(input.frame.timing.image_time - input.estimate->state_time).count(), 0.0,
        1e-9, "the prediction has reached this frame, but the observation remains 32ms old");
    }
    check(
      !permission.has_fresh_measurement, "a prediction-only frame is not a fresh measurement");
  }

  std::printf("2) a committed frame is a fresh measurement\n");
  {
    const auto input = make_input(2, 1016, /*committed=*/true);
    const auto permission = rt::evaluate_control_input(input, geometry, default_policy);
    check(permission.allow_aim, "a committed frame may aim");
    check(permission.has_fresh_measurement, "and carries a fresh measurement");
    if (permission.observation_age.has_value()) {
      check_close(
        permission.observation_age->count(), 0.0, 1e-9,
        "the observation age is zero right after a commit");
    }
  }

  std::printf("3) reusing another frame's feedback is rejected\n");
  {
    auto input = make_input(3, 1016, true);
    // 反馈来自上一帧：这是必须被抓住的缓存复用错误。
    input.feedback = make_feedback(2, 1000, true);

    const auto permission = rt::evaluate_control_input(input, geometry, default_policy);
    check(!permission.allow_aim, "stale feedback must not authorize aiming");
    check(!permission.allow_shoot_evaluation, "nor shooting");
    check(
      permission.reason == roi::Reason::inconsistent_feedback,
      "and must be reported as inconsistent_feedback");
  }

  std::printf("4) an ineligible frame never aims\n");
  {
    auto input = make_input(4, 1016, true);
    input.eligibility.allow_state_update = false;
    input.eligibility.update_issue = core::FrameIssue::pose_unavailable;

    const auto permission = rt::evaluate_control_input(input, geometry, default_policy);
    check(!permission.allow_aim, "a bad pose frame must not aim");
    check(permission.reason == roi::Reason::pose_unavailable, "and must report the pose problem");
  }

  std::printf("5) no estimate means no aim by default\n");
  {
    auto input = make_input(5, 1016, true);
    input.estimate.reset();

    const auto permission = rt::evaluate_control_input(input, geometry, default_policy);
    check(!permission.allow_aim, "without a state there is nothing to aim at");
    check(!permission.allow_shoot_evaluation, "and nothing to shoot");
  }

  std::printf("6) prediction-only aim requires an explicit policy\n");
  {
    auto input = make_input(6, 1016, true);
    input.estimate.reset();

    rt::ControlPolicy permissive;
    permissive.allow_prediction_only = true;

    const auto permission = rt::evaluate_control_input(input, geometry, permissive);
    check(
      !permission.allow_aim,
      "even an explicit prediction policy cannot authorize missing state");
    check(!permission.has_fresh_measurement, "and it is still not a fresh measurement");
  }

  std::printf("7) an observation age limit is enforced\n");
  {
    // 观测在 500ms，图像在 1016ms → 516ms。
    auto input = make_input(7, 1016, false);
    input.estimate->last_accepted_observation_time = at_ms(500);

    rt::ControlPolicy strict;
    strict.maximum_observation_age = core::Seconds{0.3};

    const auto permission = rt::evaluate_control_input(input, geometry, strict);
    check(!permission.allow_aim, "an observation older than the limit must not aim");
    check(!permission.allow_shoot_evaluation, "nor shoot");
    check(permission.reason == roi::Reason::stale_prior, "and must report a stale prior");
    if (permission.observation_age.has_value()) {
      check_close(
        permission.observation_age->count(), 0.516, 1e-9, "with the real measured age");
    }
  }

  std::printf("8) a stale prior may still aim if the policy allows, but never shoots\n");
  {
    auto input = make_input(8, 1016, false);
    input.estimate->last_accepted_observation_time = at_ms(500);

    rt::ControlPolicy tolerant;
    tolerant.maximum_observation_age = core::Seconds{0.3};
    tolerant.allow_prediction_only = true;

    const auto permission = rt::evaluate_control_input(input, geometry, tolerant);
    check(!permission.allow_aim, "prediction policy still obeys its maximum observation age");
    check(!permission.allow_shoot_evaluation, "but a stale prior must never authorize shooting");
  }

  std::printf("9) an observation from the future is refused\n");
  {
    auto input = make_input(9, 1016, false);
    input.estimate->last_accepted_observation_time = at_ms(1200);  // 晚于图像

    const auto permission = rt::evaluate_control_input(input, geometry, default_policy);
    check(!permission.allow_aim, "a future observation means the clocks disagree");
    check(
      permission.reason == roi::Reason::negative_prediction_dt,
      "and must be reported as a negative age");
  }

  std::printf("10) a state whose geometry left the catalog is not aimable\n");
  {
    auto input = make_input(10, 1016, true);

    auto changed_catalog = geometry;
    changed_catalog.catalog.definitions[0].definition_key = "different_geometry_v9";

    const auto permission = rt::evaluate_control_input(input, changed_catalog, default_policy);
    check(!permission.allow_aim, "a geometry no longer in the catalog must not be used");
    check(
      permission.reason == roi::Reason::geometry_definition_mismatch,
      "and must report the definition mismatch");
  }

  std::printf("11) a state that was never observed needs a policy to aim\n");
  {
    auto input = make_input(11, 1016, false);
    input.estimate->last_accepted_observation_time = core::TimePoint{};

    const auto permission = rt::evaluate_control_input(input, geometry, default_policy);
    check(!permission.allow_aim, "an unobserved state must not aim by default");
    check(
      permission.reason == roi::Reason::missing_observation_time,
      "and must report the missing observation time");
  }

  std::printf("12) the permission carries its own frame key\n");
  {
    const auto input = make_input(12, 1016, true);
    const auto permission = rt::evaluate_control_input(input, geometry, default_policy);
    check(
      permission.key.stream_epoch == input.frame.key.stream_epoch &&
        permission.key.frame_id == input.frame.key.frame_id,
      "the permission is bound to the frame it was computed for");
  }

  std::printf("m06_control_age: %d checks, %d failures\n", g_checks, g_failures);
  return g_failures == 0 ? 0 : 1;
}
