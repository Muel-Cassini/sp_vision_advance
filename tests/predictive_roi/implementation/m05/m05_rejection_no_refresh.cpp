// M05 验收：g2_rejection_does_not_refresh_age / g2_geometry_revision_invalidates_prior
//
// 核心命题（D-4）：
//   - 只有 state_written 且 kind ∈ {initialization, measurement} 才续期观测时间；
//   - 被拒绝的测量、纯预测、不合格帧都**不**改变 last_accepted_observation_time；
//   - 几何版本变化使旧先验失效，且不会借旧先验继续刷新目标年龄；
//   - 未知的"其它候选"不影响合法先验的更新。
#include <cmath>
#include <cstdio>
#include <string>

#include "tasks/auto_aim/observation/association.hpp"
#include "tasks/auto_aim/solver.hpp"
#include "tasks/auto_aim/tracker.hpp"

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

constexpr double kPi = 3.14159265358979323846;

auto_aim::core::ArmorGeometry synthetic_geometry(const std::string & definition_key)
{
  auto_aim::core::ArmorGeometry g;
  g.pnp_object_points = {
    {0, {0.0, 0.0675, 0.028}},
    {1, {0.0, -0.0675, 0.028}},
    {2, {0.0, -0.0675, -0.028}},
    {3, {0.0, 0.0675, -0.028}}};
  g.roi_support_points_m = {
    {0, 0.0675, 0.028}, {0, -0.0675, 0.028}, {0, -0.0675, -0.028}, {0, 0.0675, -0.028}};
  g.pitch_rad = 15.0 * kPi / 180.0;
  g.evidence = auto_aim::core::GeometryEvidence::confirmed;
  g.feature_kind = auto_aim::core::FeatureKind::rigid_panel_corners;
  g.compatible_observation.weights_key = "synthetic_weights_v1";
  g.compatible_observation.keypoint_definition_key = "synthetic_corners_tl_tr_bl_br_v1";
  g.definition_key = definition_key;
  g.class_mapping_key = "armor_properties_v1";
  g.rigid_frame_key = "armor_rigid_v1";
  g.armor_name = "three";
  g.armor_type = "small";
  g.evidence_key = "synthetic_test_asset";
  return g;
}

auto_aim::core::GeometryContext context_with(
  const std::string & definition_key, const std::string & revision)
{
  auto_aim::core::GeometryContext c;
  c.policy = auto_aim::core::GeometryPolicy::require_confirmed;
  c.use = auto_aim::core::GeometryUse::deployment;
  c.catalog.revision = revision;
  c.catalog.definitions = {synthetic_geometry(definition_key)};
  return c;
}

auto_aim::core::FrameContext make_frame(std::uint64_t frame_id, std::int64_t ms)
{
  auto_aim::core::FrameContext f;
  f.key.stream_epoch = 1;
  f.key.frame_id = frame_id;
  f.original_size = {1440, 1080};
  f.timing.image_time = auto_aim::core::TimePoint{std::chrono::milliseconds(ms)};
  f.timing.meaning = auto_aim::core::TimestampMeaning::exposure_aligned;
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

auto_aim::observation::AssociationConfig make_association_config()
{
  auto_aim::observation::AssociationConfig c;
  c.nis_upper_probability = 0.95;
  c.max_reprojection_error_px = 4.0;
  c.min_camera_depth_m = 0.5;
  c.max_observation_age = auto_aim::core::Seconds{5.0};
  return c;
}

auto_aim::observation::InitializationConfig make_initialization_config(
  const std::string & definition_key)
{
  auto_aim::observation::InitialModelRule rule;
  rule.model.geometry_catalog_revision = "synthetic-catalog-rev-1";
  rule.model.armor_count = 3;
  rule.model.rules.kind = auto_aim::core::ModelKind::normal;
  rule.model.armor_name = "three";
  rule.model.armor_type = "small";
  rule.model.geometry = synthetic_geometry(definition_key);
  rule.initial_radius_m = 0.35;
  auto_aim::core::StateCovariance cov{};
  for (std::size_t i = 0; i < auto_aim::core::state_dimension; ++i) cov[i][i] = 0.05;
  rule.initial_covariance = cov;
  rule.evidence_key = "synthetic_rule_v1";

  auto_aim::observation::InitializationConfig c;
  c.model_rules = {rule};
  return c;
}

auto_aim::observation::ImageDetections make_evidence(
  const auto_aim::core::FrameKey & key, std::uint64_t id,
  const std::vector<cv::Point2f> & corners)
{
  auto_aim::observation::ImageDetections ev;
  ev.key = key;
  ev.definition.weights_key = "synthetic_weights_v1";
  ev.definition.keypoint_definition_key = "synthetic_corners_tl_tr_bl_br_v1";

  auto_aim::observation::ImageDetection d;
  d.id = id;
  for (std::size_t i = 0; i < 4; ++i) {
    d.geometry.corners[i] = auto_aim::core::PixelPoint{corners[i].x, corners[i].y};
  }
  d.geometry.center = auto_aim::core::PixelPoint{
    (corners[0].x + corners[1].x + corners[2].x + corners[3].x) / 4.0,
    (corners[0].y + corners[1].y + corners[2].y + corners[3].y) / 4.0};
  d.confidence = 0.9;
  d.classes.encoding = auto_aim::observation::ScoreEncoding::probabilities;
  d.classes.mapping_key = "armor_properties_v1";
  d.classes.class_id = 10;
  d.classes.color_id = 0;
  d.classes.number_id = 3;
  ev.detections.push_back(d);
  return ev;
}

auto_aim::Armor make_armor(std::uint64_t id, const std::vector<cv::Point2f> & corners)
{
  auto_aim::Armor a(10, 0.9f, cv::Rect(0, 0, 100, 60), corners);
  a.observation_id = id;
  a.color = auto_aim::Color::red;
  a.type = auto_aim::ArmorType::small;
  a.name = auto_aim::ArmorName::three;
  a.priority = auto_aim::ArmorPriority::first;
  a.points = corners;
  a.center = {(corners[0].x + corners[1].x + corners[2].x + corners[3].x) / 4.0f,
              (corners[0].y + corners[1].y + corners[2].y + corners[3].y) / 4.0f};
  a.center_norm = {0.0f, 0.0f};
  a.box = cv::Rect(
    static_cast<int>(corners[0].x), static_cast<int>(corners[0].y), 100, 60);
  return a;
}

auto_aim::roi::FrameTransform identity_transform(const auto_aim::core::FrameKey & key)
{
  auto_aim::roi::FrameTransform t;
  t.key = key;
  t.original_size = {1440, 1080};
  t.crop = {0, 0, 1440, 1080};
  t.network_size = {640, 640};
  // 与真实全图预处理一致：1440x1080 等比缩放到 640x480，再底部补边到 640x640。
  t.resized_size = {640, 480};
  t.scale_x = 640.0 / 1440.0;
  t.scale_y = 480.0 / 1080.0;
  t.pad_bottom = 160;
  return t;
}

}  // namespace

int main()
{
  using namespace auto_aim;

  const std::string config = std::string(M05_REPOSITORY_ROOT) + "/configs/standard3.yaml";
  Solver solver(config);
  Tracker tracker(config, solver);

  const auto geometry = context_with("synthetic_small_v1", "synthetic-catalog-rev-1");
  const auto association = make_association_config();
  const auto initialization = make_initialization_config("synthetic_small_v1");
  observation::NoiseConfig noise;

  auto frame0 = make_frame(0, 1000);
  const std::vector<cv::Point2f> corners =
    solver.reproject_armor(Eigen::Vector3d(6.0, 0.0, 0.0), kPi, ArmorType::small, ArmorName::three);

  {
    std::list<Armor> armors{make_armor(1, corners)};
    const auto evidence = make_evidence(frame0.key, 1, corners);
    const auto first = tracker.track_frame(
      armors, frame0, full_eligibility(), evidence, association, geometry, initialization, noise,
      identity_transform(frame0.key));
    check(first.commit.state_written, "the setup frame must initialize");
  }

  // This test exercises rejection while tracking/temporarily lost, not a
  // new-target initialization after detecting has already become lost.
  for (int n=1; n<=4; ++n) {
    auto frame=make_frame(n,1000+n*16);
    std::list<Armor> armors{make_armor(n+10,corners)};
    auto evidence=make_evidence(frame.key,n+10,corners);
    auto accepted=tracker.track_frame(armors,frame,full_eligibility(),evidence,association,
      geometry,initialization,noise,identity_transform(frame.key));
    check(accepted.found_this_frame,"warmup consumes real observations");
  }
  check(tracker.state()=="tracking","rejection fixture reaches tracking through real frames");

  std::printf("1) a rejected measurement does not refresh the observation age\n");
  {
    auto frame1 = make_frame(5, 1200);

    // 一个远处的目标：距离从 6m 变成 16m。
    // 注意不能只做像素平移——圆周上相邻装甲的位姿同样"合理"，
    // 那样的观测会被正确地关联到另一个模型索引，并不构成拒绝。
    // 真正不可解释的是距离/尺度的巨大跳变：没有任何模型索引能解释它。
    const std::vector<cv::Point2f> far_corners = solver.reproject_armor(
      Eigen::Vector3d(16.0, 0.0, 0.0), kPi, ArmorType::small, ArmorName::three);

    std::list<Armor> armors{make_armor(2, far_corners)};
    const auto evidence = make_evidence(frame1.key, 2, far_corners);

    const auto before = tracker.estimator_snapshot("standard3", geometry);
    check(before.estimate.has_value(), "a prior exists");
    const auto before_time =
      before.estimate ? before.estimate->last_accepted_observation_time : core::TimePoint{};

    const auto result = tracker.track_frame(
      armors, frame1, full_eligibility(), evidence, association, geometry, initialization, noise,
      identity_transform(frame1.key));

    check(
      result.commit.consumed_observation_ids.empty(), "a geometrically inconsistent measurement must not be consumed");
    check(
      result.commit.kind != core::CommitKind::measurement,
      "and must not be reported as a measurement commit");

    const auto after = tracker.estimator_snapshot("standard3", geometry);
    check(after.estimate.has_value(), "the prior still exists");
    if (after.estimate) {
      check(
        after.estimate->last_accepted_observation_time == before_time,
        "the observation age is NOT refreshed by a rejection");
    }
  }

  std::printf("2) a prediction-only frame does not refresh the observation age either\n");
  {
    auto frame2 = make_frame(6, 1400);
    std::list<Armor> armors;
    auto evidence = make_evidence(frame2.key, 99, corners);
    evidence.detections.clear();

    const auto before = tracker.estimator_snapshot("standard3", geometry);
    const auto before_time =
      before.estimate ? before.estimate->last_accepted_observation_time : core::TimePoint{};

    const auto result = tracker.track_frame(
      armors, frame2, full_eligibility(), evidence, association, geometry, initialization, noise,
      identity_transform(frame2.key));

    check(
      result.commit.kind == core::CommitKind::prediction_only, "the frame is prediction_only");
    check(result.commit.state_written, "a miss commits one prediction without refreshing observation age");

    const auto after = tracker.estimator_snapshot("standard3", geometry);
    if (after.estimate) {
      check(
        after.estimate->last_accepted_observation_time == before_time,
        "so the observation age stays at the last real measurement");
    }
  }

  std::printf("3) a legal prior survives an unknown extra candidate\n");
  {
    auto frame3 = make_frame(7, 1600);

    std::list<Armor> armors{make_armor(3, corners), make_armor(4, corners)};

    auto evidence = make_evidence(frame3.key, 3, corners);
    auto unknown = evidence.detections.front();
    unknown.id = 4;
    unknown.classes.class_id = 999;  // 不存在的类别
    unknown.classes.number_id = -1;
    evidence.detections.push_back(unknown);

    const auto result = tracker.track_frame(
      armors, frame3, full_eligibility(), evidence, association, geometry, initialization, noise,
      identity_transform(frame3.key));

    check(
      result.commit.kind == core::CommitKind::measurement,
      "the legal observation must still commit a measurement");
    check(result.commit.state_written, "and write state");
    check(
      result.commit.consumed_observation_ids.size() == 1,
      "consuming only the legal observation, not the unknown one");
    for (auto id : result.commit.consumed_observation_ids) {
      check(id == 3, "the consumed id must be the legal one");
    }
  }

  std::printf("4) a geometry revision change invalidates the old prior\n");
  {
    const auto new_geometry = context_with("synthetic_small_v2", "synthetic-catalog-rev-2");

    const auto snapshot = tracker.estimator_snapshot("standard3", new_geometry);
    check(
      !snapshot.estimate.has_value(),
      "a prior bound to a geometry no longer in the catalog must not be served");
    check(
      snapshot.reason == core::EstimateFailure::geometry_mismatch,
      "and the reason must be geometry_mismatch");
  }

  std::printf("5) a calibration change invalidates the old prior\n");
  {
    const auto snapshot = tracker.estimator_snapshot("another_camera", geometry);
    check(
      !snapshot.estimate.has_value(), "a prior from another calibration must not be reused");
    check(
      snapshot.reason == core::EstimateFailure::calibration_mismatch,
      "and the reason must be calibration_mismatch");
  }

  std::printf("6) the valid calibration still serves the prior\n");
  {
    const auto snapshot = tracker.estimator_snapshot("standard3", geometry);
    check(snapshot.estimate.has_value(), "the matching calibration serves the state");
    check(snapshot.reason == core::EstimateFailure::none, "with no failure reason");
  }

  std::printf("m05_rejection_no_refresh: %d checks, %d failures\n", g_checks, g_failures);
  return g_failures == 0 ? 0 : 1;
}
