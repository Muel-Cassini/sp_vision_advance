// M08 验收：g4_uncertainty_floor_and_missing_errors
//
// 核心命题：
//   - 缺姿态/时间/模型证据不填零，只保留保守包络；
//   - 小 P 不能把模型偏差下限压到 0；
//   - 装甲切换/漏检有独立保守扩张；
//   - 无联合误差模型时 probability_coverage_supported 必须 false；
//   - 非法/过大扩张仍回全图；
//   - 关闭开关时结果与固定 ROI 完全一致（消融入口）。
#include <cmath>
#include <cstdio>
#include <string>

#include "m08_test_support.hpp"

namespace
{
using namespace auto_aim;
using namespace m08_test;

bool same_crop(const std::optional<core::CropRect> & a, const std::optional<core::CropRect> & b)
{
  if (!a.has_value() || !b.has_value()) return a.has_value() == b.has_value();
  return a->x == b->x && a->y == b->y && a->width == b->width && a->height == b->height;
}

bool contains(const core::CropRect & outer, const core::CropRect & inner)
{
  return outer.x <= inner.x && outer.y <= inner.y &&
         outer.x + outer.width >= inner.x + inner.width &&
         outer.y + outer.height >= inner.y + inner.height;
}

}  // namespace

int main()
{
  const std::string config = solver_config_path();
  Solver solver(config);
  const auto roi = make_roi_config();
  const auto uncertainty = make_uncertainty_config();
  const auto errors = make_empty_budget();

  std::printf("1) enabled uncertainty needs an explicit model floor and unambiguous model mode\n");
  {
    auto missing = uncertainty;
    missing.minimum_model_margin_px.reset();
    check(!roi::validate_uncertainty_config(missing).empty(), "missing model floor is rejected");

    auto negative = uncertainty;
    negative.minimum_model_margin_px = -1.0;
    check(!roi::validate_uncertainty_config(negative).empty(), "negative model floor is rejected");

    auto calibrated_without_sigma = uncertainty;
    calibrated_without_sigma.model = roi::BoundaryModel::calibrated_linearized;
    check(
      !roi::validate_uncertainty_config(calibrated_without_sigma).empty(),
      "calibrated mode without sigma multiplier is rejected");

    auto sigma_in_conservative = uncertainty;
    sigma_in_conservative.sigma_multiplier = 2.0;
    check(
      roi::validate_uncertainty_config(sigma_in_conservative).empty(),
      "a sigma multiplier may be present in conservative mode for pipeline compatibility");
    check(roi::validate_uncertainty_config(uncertainty).empty(), "the valid config passes");

    auto disabled = uncertainty;
    disabled.enabled = false;
    disabled.minimum_model_margin_px.reset();
    disabled.sigma_multiplier = -5.0;
    check(
      roi::validate_uncertainty_config(disabled).empty(),
      "a disabled uncertainty block is not validated into an error");
  }

  const auto frame = make_frame(1);
  const auto snapshot = make_snapshot();
  const auto projection = roi::project_candidate_armors(snapshot, solver, frame, roi);
  check(projection.reason == roi::Reason::none, "the synthetic projection succeeds");

  std::size_t support_count = 0;
  for (const auto & candidate : projection.candidates) {
    support_count += candidate.support_points.size();
  }
  check(!projection.candidates.empty(), "there is at least one candidate");

  std::printf("2) missing errors keep the floor, never a zero covariance\n");
  {
    const auto assessment =
      roi::assess_projection_uncertainty(snapshot, solver, frame, projection, errors, uncertainty);

    check(assessment.reason == roi::Reason::none, "missing error evidence is not an error");
    check(
      assessment.supports.size() == support_count,
      "every projected support point gets an entry");
    check(
      !assessment.probability_coverage_supported,
      "no joint model means no probability coverage claim");
    check(
      assessment.error_model_key.find("conservative") != std::string::npos,
      "the assessment is labelled conservative");

    for (const auto & support : assessment.supports) {
      check(!support.covariance_px2.has_value(), "missing evidence is not filled with a covariance");
      check(
        support.conservative_margin_px >= *uncertainty.minimum_model_margin_px - 1e-12,
        "the model floor survives missing evidence");
      check(std::isfinite(support.conservative_margin_px), "the margin is finite");
    }
  }

  std::printf("3) tiny or huge state P cannot erase the model floor without a joint model\n");
  {
    auto tiny = snapshot;
    auto huge = snapshot;
    for (std::size_t i = 0; i < core::state_dimension; ++i) {
      tiny.covariance[i][i] = 1e-12;
      huge.covariance[i][i] = 1e4;
    }

    const auto tiny_projection = roi::project_candidate_armors(tiny, solver, frame, roi);
    const auto huge_projection = roi::project_candidate_armors(huge, solver, frame, roi);

    const auto tiny_assessment = roi::assess_projection_uncertainty(
      tiny, solver, frame, tiny_projection, errors, uncertainty);
    const auto huge_assessment = roi::assess_projection_uncertainty(
      huge, solver, frame, huge_projection, errors, uncertainty);

    check(tiny_assessment.reason == roi::Reason::none, "tiny P still projects");
    check(huge_assessment.reason == roi::Reason::none, "huge P still projects");
    check(!tiny_assessment.probability_coverage_supported, "tiny P does not buy coverage");
    check(!huge_assessment.probability_coverage_supported, "huge P does not buy coverage either");

    double tiny_min = 1e9, huge_min = 1e9;
    for (const auto & support : tiny_assessment.supports) {
      tiny_min = std::min(tiny_min, support.conservative_margin_px);
    }
    for (const auto & support : huge_assessment.supports) {
      huge_min = std::min(huge_min, support.conservative_margin_px);
    }
    // 保守包络也必须传播已知的状态不确定性：小 P 只是增量小，
    // 大 P 必须让 margin 明显变大（或直接回退全图），绝不能都压回 floor。
    check(
      tiny_min >= *uncertainty.minimum_model_margin_px,
      "a tiny P never goes below the configured floor");
    check(
      huge_min > *uncertainty.minimum_model_margin_px + 1.0,
      "a huge P must expand the conservative envelope, not collapse to the floor");
    check(
      huge_min > tiny_min,
      "a larger state covariance must produce a larger conservative margin");
    check(
      !huge_assessment.probability_coverage_supported,
      "an expanded conservative envelope still claims no probability coverage");
  }

  std::printf("4) missing pose/time evidence is not silently zero\n");
  {
    auto no_pose = frame;
    no_pose.pose.quality = core::PoseQuality::unavailable;
    const auto assessment =
      roi::assess_projection_uncertainty(snapshot, solver, no_pose, projection, errors, uncertainty);
    check(
      assessment.reason == roi::Reason::pose_unavailable,
      "unavailable pose rejects uncertainty propagation");
    check(assessment.supports.empty(), "and produces no support covariance");

    auto no_time_evidence = errors;
    no_time_evidence.bounded_pose_angle_rad = 0.0;
    const auto time_assessment = roi::assess_projection_uncertainty(
      snapshot, solver, frame, projection, no_time_evidence, uncertainty);
    check(time_assessment.reason == roi::Reason::none, "pose-only evidence still assesses");
    check(
      !time_assessment.probability_coverage_supported,
      "missing time evidence still forbids a probability claim");
  }

  std::printf("5) invalid error budgets are rejected instead of being clamped\n");
  {
    auto bad_covariance = errors;
    bad_covariance.joint_error_model_validated = true;
    bad_covariance.camera_pose_covariance = std::array<std::array<double, 6>, 6>{};
    (*bad_covariance.camera_pose_covariance)[0][0] = -1.0;
    const auto assessment = roi::assess_projection_uncertainty(
      snapshot, solver, frame, projection, bad_covariance, uncertainty);
    check(
      assessment.reason == roi::Reason::invalid_configuration,
      "a non-PSD pose covariance is rejected");

    // 正对角但负特征值（[[1,2],[2,1]] 的 2x2 子块）：只查对角会误放行。
    auto indefinite_pose = errors;
    indefinite_pose.joint_error_model_validated = true;
    indefinite_pose.camera_pose_covariance = std::array<std::array<double, 6>, 6>{};
    for (std::size_t i = 0; i < 6; ++i)
      (*indefinite_pose.camera_pose_covariance)[i][i] = 1.0;
    (*indefinite_pose.camera_pose_covariance)[0][1] = 2.0;
    (*indefinite_pose.camera_pose_covariance)[1][0] = 2.0;
    const auto indefinite_pose_assessment = roi::assess_projection_uncertainty(
      snapshot, solver, frame, projection, indefinite_pose, uncertainty);
    check(
      indefinite_pose_assessment.reason == roi::Reason::invalid_configuration,
      "a positive-diagonal indefinite pose covariance is rejected");

    auto indefinite_state = snapshot;
    indefinite_state.covariance[0][1] = indefinite_state.covariance[1][0] = 0.02;
    const auto indefinite_state_assessment = roi::assess_projection_uncertainty(
      indefinite_state, solver, frame, projection, errors, uncertainty);
    check(
      indefinite_state_assessment.reason == roi::Reason::invalid_target,
      "a positive-diagonal indefinite state covariance is rejected");

    auto bad_time = errors;
    bad_time.image_time_variance_s2 = -1.0;
    const auto time_assessment = roi::assess_projection_uncertainty(
      snapshot, solver, frame, projection, bad_time, uncertainty);
    check(
      time_assessment.reason == roi::Reason::invalid_configuration,
      "a negative time variance is rejected");
  }

  std::printf("6) armor switch/miss adds an independent conservative margin\n");
  {
    const auto assessment =
      roi::assess_projection_uncertainty(snapshot, solver, frame, projection, errors, uncertainty);
    const auto base = roi::build_roi_bounds(
      projection, frame, core::Seconds{0.032}, roi);
    check(base.crop.has_value(), "the fixed ROI is valid");

    const auto stable = roi::expand_uncertain_bounds(
      base, projection, assessment, frame, false, roi, uncertainty);
    const auto switched = roi::expand_uncertain_bounds(
      base, projection, assessment, frame, true, roi, uncertainty);

    check(stable.reason == roi::Reason::none, "stable expansion succeeds");
    check(switched.reason == roi::Reason::none, "switch expansion succeeds");
    check(stable.crop.has_value() && switched.crop.has_value(), "both keep a usable ROI");
    check(
      contains(*switched.crop, *stable.crop),
      "armor switch expansion is a superset of the stable expansion");
    check(
      switched.crop->width >= stable.crop->width + 2 * static_cast<int>(*uncertainty.switch_margin_px),
      "switch margin is not erased by a tiny P");
  }

  std::printf("7) disabling uncertainty reproduces the fixed ROI exactly\n");
  {
    auto disabled = uncertainty;
    disabled.enabled = false;

    const auto assessment =
      roi::assess_projection_uncertainty(snapshot, solver, frame, projection, errors, disabled);
    check(assessment.reason == roi::Reason::roi_disabled, "disabled assessment reports roi_disabled");
    check(assessment.supports.empty(), "disabled assessment produces no supports");

    const auto base = roi::build_roi_bounds(projection, frame, core::Seconds{0.032}, roi);
    const auto expanded = roi::expand_uncertain_bounds(
      base, projection, assessment, frame, true, roi, disabled);
    check(expanded.reason == base.reason, "disabled expansion keeps the base reason");
    check(same_crop(expanded.crop, base.crop), "disabled expansion keeps the exact base crop");
  }

  std::printf("8) over-expansion still falls back to full search\n");
  {
    const auto assessment =
      roi::assess_projection_uncertainty(snapshot, solver, frame, projection, errors, uncertainty);

    auto base_config = roi;
    base_config.max_crop_area_ratio = 1.0;
    const auto base = roi::build_roi_bounds(
      projection, frame, core::Seconds{0.032}, base_config);
    check(base.crop.has_value(), "the unrestricted base ROI is valid");

    auto restrictive = roi;
    restrictive.max_crop_area_ratio = 0.001;
    const auto expanded = roi::expand_uncertain_bounds(
      base, projection, assessment, frame, true, restrictive, uncertainty);
    check(
      expanded.reason == roi::Reason::excessive_roi_area,
      "an over-expanded ROI falls back to full search");
    check(!expanded.crop.has_value(), "and does not return a fake crop");

    auto no_switch_margin = uncertainty;
    no_switch_margin.switch_margin_px.reset();
    const auto missing_switch = roi::expand_uncertain_bounds(
      base, projection, assessment, frame, true, roi, no_switch_margin);
    check(
      missing_switch.reason == roi::Reason::invalid_configuration,
      "switch expansion without its configured margin is rejected");
  }

  std::printf("9) bad projection or bad frame identity does not produce bounds\n");
  {
    const auto assessment =
      roi::assess_projection_uncertainty(snapshot, solver, frame, projection, errors, uncertainty);

    auto empty = projection;
    empty.candidates.clear();
    empty.reason = roi::Reason::invalid_projection;
    const auto empty_assessment =
      roi::assess_projection_uncertainty(snapshot, solver, frame, empty, errors, uncertainty);
    check(
      empty_assessment.reason == roi::Reason::invalid_projection,
      "an empty projection is rejected before propagation");

    auto other_frame = make_frame(2);
    const auto mismatch = roi::assess_projection_uncertainty(
      snapshot, solver, other_frame, projection, errors, uncertainty);
    check(
      mismatch.reason == roi::Reason::frame_mismatch,
      "a projection from another frame is rejected");

    auto negative_dt = snapshot;
    negative_dt.state_time = core::TimePoint{std::chrono::milliseconds(1017)};
    const auto negative_assessment = roi::assess_projection_uncertainty(
      negative_dt, solver, frame, projection, errors, uncertainty);
    check(
      negative_assessment.reason == roi::Reason::negative_prediction_dt,
      "a state later than the image is rejected instead of extrapolated backwards");

    auto bad_covariance = snapshot;
    bad_covariance.covariance[0][1] = 0.5;
    bad_covariance.covariance[1][0] = 0.0;
    const auto covariance_assessment = roi::assess_projection_uncertainty(
      bad_covariance, solver, frame, projection, errors, uncertainty);
    check(
      covariance_assessment.reason == roi::Reason::invalid_target,
      "an asymmetric state covariance is rejected");
  }

  std::printf("10) known time bounds and state uncertainty expand the conservative margin\n");
  {
    auto moving = snapshot;
    moving.mean.values[static_cast<std::size_t>(core::StateComponent::velocity_y)] = 2.0;
    const auto moving_projection =
      roi::project_candidate_armors(moving, solver, frame, roi);
    check(moving_projection.reason == roi::Reason::none, "the moving target projects");

    auto bounded_time = make_empty_budget();
    bounded_time.bounded_time_error = core::Seconds{0.05};
    const auto time_only = roi::assess_projection_uncertainty(
      moving, solver, frame, moving_projection, bounded_time, uncertainty);
    check(time_only.reason == roi::Reason::none, "the bounded-time assessment succeeds");
    check(!time_only.supports.empty(), "the bounded-time assessment has supports");
    const double time_only_margin =
      time_only.supports.empty() ? 0.0 : time_only.supports.front().conservative_margin_px;
    check(
      time_only_margin > *uncertainty.minimum_model_margin_px + 1e-9,
      "a nonzero time bound expands the margin even without a time variance");

    auto with_variance = bounded_time;
    with_variance.image_time_variance_s2 = 1e-6;
    const auto variance_assessment = roi::assess_projection_uncertainty(
      moving, solver, frame, moving_projection, with_variance, uncertainty);
    check(
      variance_assessment.reason == roi::Reason::none,
      "the bounded-time plus variance assessment succeeds");
    const double variance_margin = variance_assessment.supports.empty()
                                    ? 0.0
                                    : variance_assessment.supports.front().conservative_margin_px;
    check(
      variance_margin >= time_only_margin - 1e-9,
      "adding a time variance does not shrink the known time-bound envelope");

    auto huge = snapshot;
    for (std::size_t i = 0; i < core::state_dimension; ++i)
      for (std::size_t j = 0; j < core::state_dimension; ++j)
        huge.covariance[i][j] = (i == j) ? 1e4 : 0.0;
    const auto huge_projection = roi::project_candidate_armors(huge, solver, frame, roi);
    const auto huge_assessment = roi::assess_projection_uncertainty(
      huge, solver, frame, huge_projection, errors, uncertainty);
    const double huge_margin = huge_assessment.supports.empty()
                                 ? 0.0
                                 : huge_assessment.supports.front().conservative_margin_px;
    check(
      huge_assessment.reason != roi::Reason::none ||
        huge_margin > *uncertainty.minimum_model_margin_px + 1.0,
      "a known large P expands the envelope or triggers an explicit fallback");
  }

  std::printf("checks=%d failures=%d\n", checks(), failures());
  return failures() == 0 ? 0 : 1;
}
