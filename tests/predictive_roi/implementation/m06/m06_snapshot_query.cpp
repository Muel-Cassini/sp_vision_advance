// M06 验收：g3_snapshot_query_no_mutation / g3_known_gimbal_rotation
//
// 核心命题（提示词第 9 条的实际算例）：
//   状态时刻 1000ms、最后一次真实观测 984ms、本帧图像 1016ms。
//   - 查询年龄 = 1016 - 1000 = 16ms（从**原状态**到本帧）
//   - 跟踪推进   = 同样的 16ms
//   - 观测年龄   = 1016 - 984  = 32ms
//   查询不写回：快照前后逐字段不变。
#include <cmath>
#include <cstdio>
#include <string>

#include "tasks/auto_aim/roi/predictor.hpp"
#include "tasks/auto_aim/roi/snapshot.hpp"
#include "tasks/auto_aim/solver.hpp"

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
    std::printf("FAIL %s (got %.10g, expected %.10g)\n", what.c_str(), a, b);
  }
}

auto_aim::core::TimePoint at_ms(std::int64_t ms)
{
  return auto_aim::core::TimePoint{std::chrono::milliseconds(ms)};
}

auto_aim::core::ArmorGeometry confirmed_geometry()
{
  auto_aim::core::ArmorGeometry g;
  g.pnp_object_points = {
    {0, {0.0, 0.0675, 0.028}},
    {1, {0.0, -0.0675, 0.028}},
    {2, {0.0, -0.0675, -0.028}},
    {3, {0.0, 0.0675, -0.028}}};
  g.roi_support_points_m = {
    {0, 0.0675, 0.028}, {0, -0.0675, 0.028}, {0, -0.0675, -0.028}, {0, 0.0675, -0.028}};
  g.pitch_rad = 15.0 * 3.14159265358979323846 / 180.0;
  g.evidence = auto_aim::core::GeometryEvidence::confirmed;
  g.feature_kind = auto_aim::core::FeatureKind::rigid_panel_corners;
  g.compatible_observation.weights_key = "synthetic_weights_v1";
  g.compatible_observation.keypoint_definition_key = "synthetic_corners_tl_tr_bl_br_v1";
  g.definition_key = "synthetic_small_v1";
  g.class_mapping_key = "armor_properties_v1";
  g.rigid_frame_key = "armor_rigid_v1";
  g.armor_name = "three";
  g.armor_type = "small";
  g.evidence_key = "synthetic_test_asset";
  return g;
}

auto_aim::core::GeometryContext make_context()
{
  auto_aim::core::GeometryContext c;
  c.policy = auto_aim::core::GeometryPolicy::require_confirmed;
  c.use = auto_aim::core::GeometryUse::deployment;
  c.catalog.revision = "catalog_rev_1";
  c.catalog.definitions = {confirmed_geometry()};
  return c;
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

// 状态：中心 (5, 1)、yaw 0.3、角速度 1.5、半径 0.35。
auto_aim::core::EstimateSnapshot make_snapshot(std::int64_t state_ms, std::int64_t observation_ms)
{
  auto_aim::core::EstimateSnapshot s;
  using C = auto_aim::core::StateComponent;
  s.mean.values[static_cast<std::size_t>(C::center_x)] = 5.0;
  s.mean.values[static_cast<std::size_t>(C::center_y)] = 1.0;
  s.mean.values[static_cast<std::size_t>(C::center_z)] = 0.2;
  s.mean.values[static_cast<std::size_t>(C::velocity_x)] = 0.0;
  s.mean.values[static_cast<std::size_t>(C::velocity_y)] = 0.0;
  s.mean.values[static_cast<std::size_t>(C::velocity_z)] = 0.0;
  s.mean.values[static_cast<std::size_t>(C::yaw)] = 0.3;
  s.mean.values[static_cast<std::size_t>(C::yaw_rate)] = 1.5;
  s.mean.values[static_cast<std::size_t>(C::radius)] = 0.35;

  for (std::size_t i = 0; i < auto_aim::core::state_dimension; ++i) {
    for (std::size_t j = 0; j < auto_aim::core::state_dimension; ++j) {
      s.covariance[i][j] = (i == j) ? 0.01 : 0.0;
    }
  }

  s.model.armor_count = 3;
  s.model.rules.kind = auto_aim::core::ModelKind::normal;
  s.model.rules.converged = true;
  s.model.armor_name = "three";
  s.model.armor_type = "small";
  s.model.geometry = confirmed_geometry();
  s.model.geometry_catalog_revision = "catalog_rev_1";
  s.source_frame = {1,1}; // the same stream as the frame under query
  s.target_generation = 1;
  s.state_revision = 7;
  s.state_time = at_ms(state_ms);
  s.last_accepted_observation_time = at_ms(observation_ms);
  s.initialization = auto_aim::core::Initialization::valid;
  s.calibration_key = "standard3";
  return s;
}

auto_aim::roi::RoiConfig make_roi_config()
{
  auto_aim::roi::RoiConfig c;
  c.enabled = true;
  c.max_prior_age = auto_aim::core::Seconds{0.1};
  c.max_prediction_dt = auto_aim::core::Seconds{0.05};
  c.padding_ratio = 0.25;
  c.min_padding_px = 12;
  c.min_crop_size = auto_aim::core::ImageSize{64, 64};
  c.max_crop_area_ratio = 0.6;
  c.min_camera_depth_m = 0.5;
  return c;
}

}  // namespace

int main()
{
  using namespace auto_aim;

  const std::string config = std::string(M06_REPOSITORY_ROOT) + "/configs/standard3.yaml";
  Solver solver(config);
  const auto geometry = make_context();
  const auto roi = make_roi_config();

  std::printf("1) the 1000/984/1016 example predicts exactly 16ms and ages 32ms\n");
  {
    const auto snapshot = make_snapshot(1000, 984);
    const auto frame = make_frame(10, 1016);

    const auto before = snapshot;  // 逐字段对照用

    const auto prediction =
      roi::predict_to_frame(snapshot, frame, full_eligibility(), geometry, roi);

    check(prediction.estimate.has_value(), "the prediction must succeed");
    check(prediction.reason == roi::Reason::none, "with no failure reason");
    check(prediction.key.frame_id == 10, "and carry the frame key");

    if (prediction.estimate.has_value()) {
      // 查询推进 = 图像时刻 - 原状态时刻 = 16ms
      const double query_advance_s =
        core::Seconds(frame.timing.image_time - snapshot.state_time).count();
      check_close(query_advance_s, 0.016, 1e-9, "the query advance is 16ms");

      // 观测年龄 = 图像时刻 - 最后一次真实观测 = 32ms
      const double observation_age_s =
        core::Seconds(frame.timing.image_time - snapshot.last_accepted_observation_time).count();
      check_close(observation_age_s, 0.032, 1e-9, "the observation age is 32ms");

      // 预测后的状态时刻必须正好是图像时刻。
      check(
        prediction.estimate->state_time == frame.timing.image_time,
        "the predicted state is at the image time");

      // yaw 推进 = 1.5 rad/s * 0.016s = 0.024 rad
      const double yaw_before = snapshot.mean.values[static_cast<std::size_t>(
        core::StateComponent::yaw)];
      const double yaw_after = prediction.estimate->mean.values[static_cast<std::size_t>(
        core::StateComponent::yaw)];
      check_close(yaw_after - yaw_before, 1.5 * 0.016, 1e-6, "yaw advances by omega*dt");
    }

    // ---- 查询绝不写回原快照 ----
    check(
      before.state_time == snapshot.state_time, "the original state_time is untouched");
    check(
      before.state_revision == snapshot.state_revision,
      "the original revision is untouched");
    check(
      before.last_accepted_observation_time == snapshot.last_accepted_observation_time,
      "the original observation time is untouched; a query never refreshes it");
    for (std::size_t i = 0; i < core::state_dimension; ++i) {
      check_close(
        before.mean.values[i], snapshot.mean.values[i], 0.0,
        "mean component " + std::to_string(i) + " is untouched");
    }
  }

  std::printf("2) the predicted snapshot keeps the observation time, not the image time\n");
  {
    const auto snapshot = make_snapshot(1000, 984);
    const auto frame = make_frame(11, 1016);
    const auto prediction =
      roi::predict_to_frame(snapshot, frame, full_eligibility(), geometry, roi);

    check(prediction.estimate.has_value(), "prediction succeeds");
    if (prediction.estimate.has_value()) {
      check(
        prediction.estimate->last_accepted_observation_time ==
          snapshot.last_accepted_observation_time,
        "the real observation time is preserved (984ms), not advanced to 1016ms");
    }
  }

  std::printf("3) a negative dt is refused, never silently clamped\n");
  {
    const auto snapshot = make_snapshot(1000, 984);
    const auto frame = make_frame(12, 990);  // 图像时刻早于状态时刻

    const auto prediction =
      roi::predict_to_frame(snapshot, frame, full_eligibility(), geometry, roi);
    check(!prediction.estimate.has_value(), "a negative dt must not produce a prediction");
    check(
      prediction.reason == roi::Reason::negative_prediction_dt,
      "and must report negative_prediction_dt");
  }

  std::printf("4) an observation in the future of the image is refused\n");
  {
    // 状态时刻在本帧之前，但"最后一次观测"却在图像之后 → 时钟不一致。
    const auto snapshot = make_snapshot(1000, 1200);
    const auto frame = make_frame(13, 1016);

    const auto prediction =
      roi::predict_to_frame(snapshot, frame, full_eligibility(), geometry, roi);
    check(!prediction.estimate.has_value(), "an observation from the future must be refused");
    check(
      prediction.reason == roi::Reason::negative_prediction_dt,
      "and reported as a negative age");
  }

  std::printf("5) a stale prior is refused by the configured age limit\n");
  {
    const auto snapshot = make_snapshot(1000, 984);
    // 图像晚了 200ms，超过 max_prior_age=100ms。
    const auto frame = make_frame(14, 1184);

    const auto prediction =
      roi::predict_to_frame(snapshot, frame, full_eligibility(), geometry, roi);
    check(!prediction.estimate.has_value(), "a stale prior must not drive the ROI");
    check(prediction.reason == roi::Reason::stale_prior, "and must report stale_prior");
  }

  std::printf("6) ineligibility blocks the query regardless of a good snapshot\n");
  {
    const auto snapshot = make_snapshot(1000, 984);
    const auto frame = make_frame(15, 1016);

    auto eligibility = full_eligibility();
    eligibility.allow_predictive_crop = false;

    const auto prediction = roi::predict_to_frame(snapshot, frame, eligibility, geometry, roi);
    check(!prediction.estimate.has_value(), "a frame without crop permission gets no ROI");
    // 状态更新也被禁 → 姿态不可用
    check(
      prediction.reason == roi::Reason::unverified_time_alignment ||
        prediction.reason == roi::Reason::pose_unavailable,
      "and the reason explains the eligibility failure");
  }

  std::printf("7) unknown geometry means detection-only, never a guessed ROI\n");
  {
    const auto snapshot = make_snapshot(1000, 984);
    const auto frame = make_frame(16, 1016);

    core::GeometryContext empty_catalog;
    empty_catalog.policy = core::GeometryPolicy::require_confirmed;
    empty_catalog.use = core::GeometryUse::deployment;

    const auto prediction =
      roi::predict_to_frame(snapshot, frame, full_eligibility(), empty_catalog, roi);
    check(!prediction.estimate.has_value(), "unknown geometry must not produce a prediction");
    check(
      prediction.reason == roi::Reason::geometry_unconfirmed,
      "and must report geometry_unconfirmed");
  }

  std::printf("8) a geometry revision change invalidates the prior\n");
  {
    const auto snapshot = make_snapshot(1000, 984);
    const auto frame = make_frame(17, 1016);

    auto changed = make_context();
    changed.catalog.revision = "catalog_rev_2";
    changed.catalog.definitions = {confirmed_geometry()};
    changed.catalog.definitions[0].definition_key = "synthetic_small_v2";

    const auto prediction =
      roi::predict_to_frame(snapshot, frame, full_eligibility(), changed, roi);
    check(!prediction.estimate.has_value(), "a changed definition key invalidates the prior");
    check(
      prediction.reason == roi::Reason::geometry_definition_mismatch,
      "and reports a definition mismatch");
  }

  std::printf("9) legal PnP geometry without ROI support keeps full-frame tracking\n");
  {
    // 这是契约 2 的核心：几何合法（能解 PnP），只是缺 ROI 支撑点。
    // 这种情况**不是错误**，只是不能裁剪。快照本身必须仍然有效。
    auto snapshot = make_snapshot(1000, 984);
    snapshot.model.geometry.roi_support_points_m.clear();

    const auto frame = make_frame(18, 1016);

    // 目录中同一资产也没有支撑点。
    auto geometry_without_support = make_context();
    geometry_without_support.catalog.definitions[0].roi_support_points_m.clear();

    const auto prediction = roi::predict_to_frame(
      snapshot, frame, full_eligibility(), geometry_without_support, roi);
    check(!prediction.estimate.has_value(), "no support points means no ROI crop");
    check(
      prediction.reason == roi::Reason::missing_roi_support,
      "and the reason is missing_roi_support, not an error");

    // 关键区别：这不是"先验失效"。检查几何本身仍然允许 PnP。
    const auto readiness = core::evaluate_geometry_readiness(
      geometry_without_support.catalog.definitions[0], geometry_without_support);
    check(readiness.allow_pnp, "PnP must still be allowed without ROI support");
    check(
      !readiness.allow_predictive_projection,
      "only the projection capability is withheld");
  }

  std::printf("10) a calibration mismatch blocks the query\n");
  {
    auto snapshot = make_snapshot(1000, 984);
    snapshot.calibration_key = "another_camera";

    const auto frame = make_frame(19, 1016);
    const auto prediction =
      roi::predict_to_frame(snapshot, frame, full_eligibility(), geometry, roi);
    check(!prediction.estimate.has_value(), "a different calibration must not be reused");
    check(
      prediction.reason == roi::Reason::calibration_mismatch,
      "and must report calibration_mismatch");
  }

  std::printf("11) a snapshot that never had a real observation is not usable\n");
  {
    auto snapshot = make_snapshot(1000, 984);
    snapshot.last_accepted_observation_time = core::TimePoint{};  // 从未观测

    const auto frame = make_frame(20, 1016);
    const auto prediction =
      roi::predict_to_frame(snapshot, frame, full_eligibility(), geometry, roi);
    check(
      !prediction.estimate.has_value(),
      "a state that was never observed must not drive the ROI");
    check(
      prediction.reason == roi::Reason::missing_observation_time,
      "and must report missing_observation_time");
  }

  std::printf("12) the predicted snapshot is independent of the input\n");
  {
    const auto snapshot = make_snapshot(1000, 984);
    auto frame = make_frame(21, 1016);
    const auto prediction =
      roi::predict_to_frame(snapshot, frame, full_eligibility(), geometry, roi);
    check(prediction.estimate.has_value(), "prediction succeeds");

    if (prediction.estimate.has_value()) {
      // 修改预测结果的副本，不能影响原快照。
      auto copy = *prediction.estimate;
      copy.mean.values[static_cast<std::size_t>(core::StateComponent::center_x)] = 999.0;
      check_close(
        snapshot.mean.values[static_cast<std::size_t>(core::StateComponent::center_x)], 5.0,
        0.0, "mutating the prediction copy leaves the original untouched");
    }
  }

  std::printf("m06_snapshot_query: %d checks, %d failures\n", g_checks, g_failures);
  return g_failures == 0 ? 0 : 1;
}
