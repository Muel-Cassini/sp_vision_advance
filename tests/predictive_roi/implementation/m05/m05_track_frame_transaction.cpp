// M05 验收：g2_initialization_single_consumption / g2_unknown_candidate_isolation
//             一帧一次正式提交（D-2 五选一）
//
// 端到端：用真实 Solver 把**选定的世界位姿**投影成像素，再把像素喂回检测链，
// 使 PnP 恢复同一个位姿。这样测的是事务与关联语义，不依赖任何"看起来对"的假设。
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
constexpr double kLightbarLength = 56e-3;
constexpr double kSmallArmorWidth = 135e-3;

// 与 Solver 的 SMALL_ARMOR_POINTS 一致的物点，但显式声明为
// "已确认的合成测试资产"——绝不是真实新赛季几何。
auto_aim::core::ArmorGeometry synthetic_confirmed_geometry()
{
  auto_aim::core::ArmorGeometry g;
  g.pnp_object_points = {
    {0, {0.0, kSmallArmorWidth / 2, kLightbarLength / 2}},
    {1, {0.0, -kSmallArmorWidth / 2, kLightbarLength / 2}},
    {2, {0.0, -kSmallArmorWidth / 2, -kLightbarLength / 2}},
    {3, {0.0, kSmallArmorWidth / 2, -kLightbarLength / 2}}};
  g.roi_support_points_m = {
    {0, kSmallArmorWidth / 2, kLightbarLength / 2},
    {0, -kSmallArmorWidth / 2, kLightbarLength / 2},
    {0, -kSmallArmorWidth / 2, -kLightbarLength / 2},
    {0, kSmallArmorWidth / 2, -kLightbarLength / 2}};
  g.pitch_rad = 15.0 * kPi / 180.0;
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
  c.catalog.revision = "synthetic-catalog-rev-1";
  c.catalog.definitions = {synthetic_confirmed_geometry()};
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
  f.pose.q_imubody_to_imuabs_wxyz = {1, 0, 0, 0};  // 恒等：世界系 == 云台系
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
  c.max_observation_age = auto_aim::core::Seconds{0.5};
  return c;
}

auto_aim::observation::InitializationConfig make_initialization_config()
{
  auto_aim::observation::InitialModelRule rule;
  rule.model.armor_count = 3;
  rule.model.rules.kind = auto_aim::core::ModelKind::normal;
  rule.model.armor_name = "three";
  rule.model.armor_type = "small";
  rule.model.geometry = synthetic_confirmed_geometry();
  rule.model.geometry_catalog_revision = "synthetic-catalog-rev-1";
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
  d.classes.class_id = 10;  // armor_properties[10] = red / three / small
  d.classes.color_id = 0;   // red
  d.classes.number_id = 3;  // three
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

  const auto geometry = make_context();
  const auto association = make_association_config();
  const auto initialization = make_initialization_config();
  observation::NoiseConfig noise;

  // 用 Solver 自己的投影把选定世界位姿变成像素。这里投影的是**检测角点**
  // （与 SMALL_ARMOR_POINTS 同序），而 ProjectedArmor.support_points 是搜索支撑，
  // 契约禁止把支撑点当检测角点，所以不能用 reproject_armor_checked 取角点。
  auto frame1 = make_frame(1, 1000);
  const std::vector<cv::Point2f> corners1 =
    solver.reproject_armor(Eigen::Vector3d(6.0, 0.0, 0.0), kPi, ArmorType::small, ArmorName::three);

  std::printf("1) the first frame initializes exactly once\n");
  {
    std::list<Armor> armors{make_armor(11, corners1)};
    const auto evidence = make_evidence(frame1.key, 11, corners1);

    const auto result = tracker.track_frame(
      armors, frame1, full_eligibility(), evidence, association, geometry, initialization, noise,
      identity_transform(frame1.key));

    check(
      result.commit.kind == core::CommitKind::initialization,
      "the first usable frame must commit an initialization");
    check(result.commit.state_written, "and it must actually write state");
    check(result.commit.failure == core::CommitFailure::none, "with no failure");
    check(result.commit.resulting_cursor.state_revision == 1, "revision becomes 1");
    check(result.commit.resulting_cursor.target_generation == 1, "generation becomes 1");
    check(
      result.commit.last_accepted_observation_time.has_value() &&
        *result.commit.last_accepted_observation_time == frame1.timing.image_time,
      "the observation time is the image time");
    check(result.found_this_frame, "the frame counts as found");
    check(result.estimate.has_value(), "a post-commit snapshot is exported");
    if (result.estimate.has_value()) {
      check(result.estimate->state_revision == 1, "the snapshot is post-commit");
      check(result.estimate->model.armor_count == 3, "the model is the initialized one");
    }
    check(
      result.commit.consumed_observation_ids.size() == 1,
      "the initialization consumes its observation exactly once");
  }

  std::printf("2) replaying the same frame is refused, not fused twice\n");
  {
    std::list<Armor> armors{make_armor(11, corners1)};
    const auto evidence = make_evidence(frame1.key, 11, corners1);

    const auto before = tracker.estimator_snapshot("standard3", geometry);
    check(before.estimate.has_value(), "state exists before the replay");

    const auto result = tracker.track_frame(
      armors, frame1, full_eligibility(), evidence, association, geometry, initialization, noise,
      identity_transform(frame1.key));

    check(!result.commit.state_written, "a duplicate frame must not write state");
    check(
      result.commit.failure == core::CommitFailure::duplicate_frame,
      "and must report duplicate_frame");

    const auto after = tracker.estimator_snapshot("standard3", geometry);
    check(after.estimate.has_value(), "state still exists");
    if (before.estimate && after.estimate) {
      check(
        after.estimate->state_revision == before.estimate->state_revision,
        "and its revision did not advance");
    }
  }

  std::printf("3) a later frame with a valid measurement commits exactly one update\n");
  {
    const auto prior = tracker.estimator_snapshot("standard3", geometry);
    check(prior.estimate.has_value(), "a prior exists");

    auto frame2 = make_frame(2, 1100);
    std::list<Armor> armors{make_armor(12, corners1)};
    const auto evidence = make_evidence(frame2.key, 12, corners1);

    const auto result = tracker.track_frame(
      armors, frame2, full_eligibility(), evidence, association, geometry, initialization, noise,
      identity_transform(frame2.key));

    check(
      result.commit.kind == core::CommitKind::measurement,
      "a valid measurement frame must commit a measurement");
    check(result.commit.state_written, "and write state");
    check(result.formal_prediction_count == 1, "measurement performs one motion prediction");
    check(result.targets && result.targets->size() == 1,
      "committed corrected state produces an independent control target");
    check(
      result.commit.resulting_cursor.target_generation == 1,
      "measurement must not change the generation");
    if (prior.estimate) {
      check(
        result.commit.resulting_cursor.state_revision == prior.estimate->state_revision + 1,
        "and must advance the revision by exactly one");
    }
  }

  std::printf("4) an ineligible frame commits nothing\n");
  {
    auto frame3 = make_frame(3, 1200);
    std::list<Armor> armors{make_armor(13, corners1)};
    const auto evidence = make_evidence(frame3.key, 13, corners1);

    auto eligibility = full_eligibility();
    eligibility.allow_state_update = false;

    const auto before = tracker.estimator_snapshot("standard3", geometry);
    const auto result = tracker.track_frame(
      armors, frame3, eligibility, evidence, association, geometry, initialization, noise,
      identity_transform(frame3.key));

    check(!result.commit.state_written, "an ineligible frame must not write state");
    check(result.commit.kind == core::CommitKind::none, "and must not claim any commit kind");
    check(!result.estimate.has_value(), "and must not export a new snapshot");

    const auto after = tracker.estimator_snapshot("standard3", geometry);
    if (before.estimate && after.estimate) {
      check(
        after.estimate->state_revision == before.estimate->state_revision,
        "the revision is untouched");
      check(
        after.estimate->last_accepted_observation_time ==
          before.estimate->last_accepted_observation_time,
        "and so is the observation time");
    }
  }

  std::printf("5) a frame with no detection is a prediction, not a refresh\n");
  {
    auto frame4 = make_frame(4, 1300);
    std::list<Armor> armors;
    auto evidence = make_evidence(frame4.key, 999, corners1);
    evidence.detections.clear();

    const auto before = tracker.estimator_snapshot("standard3", geometry);
    const auto result = tracker.track_frame(
      armors, frame4, full_eligibility(), evidence, association, geometry, initialization, noise,
      identity_transform(frame4.key));

    check(
      result.commit.kind == core::CommitKind::prediction_only,
      "a detection-free frame is reported as prediction_only");
    check(result.commit.state_written, "which commits the predicted state exactly once");
    check(result.formal_prediction_count == 1, "miss performs one motion prediction");
    check(result.commit.consumed_observation_ids.empty(), "miss consumes no image evidence");
    const auto duplicate = tracker.track_frame(armors, frame4, full_eligibility(), evidence,
      association, geometry, initialization, noise, identity_transform(frame4.key));
    check(!duplicate.commit.state_written &&
      duplicate.commit.failure == core::CommitFailure::duplicate_frame,
      "a prediction-only frame cannot commit a second time");
    check(result.estimate.has_value(), "but still yields the predicted prior for queries");
    if (result.estimate.has_value()) {
      check(
        result.estimate->state_time == frame4.timing.image_time,
        "predicted to this frame's time");
    }

    const auto after = tracker.estimator_snapshot("standard3", geometry);
    if (before.estimate && after.estimate) {
      check(
        after.estimate->last_accepted_observation_time ==
          before.estimate->last_accepted_observation_time,
        "and the real observation time is not refreshed");
    }
  }

  std::printf("6) an unconfirmed geometry never initializes\n");
  {
    Solver solver2(config);
    Tracker tracker2(config, solver2);

    auto frame5 = make_frame(5, 1400);
    std::list<Armor> armors{make_armor(15, corners1)};
    const auto evidence = make_evidence(frame5.key, 15, corners1);

    core::GeometryContext empty_context;
    empty_context.policy = core::GeometryPolicy::require_confirmed;
    empty_context.use = core::GeometryUse::deployment;

    const auto result = tracker2.track_frame(
      armors, frame5, full_eligibility(), evidence, association, empty_context, initialization,
      noise, identity_transform(frame5.key));

    check(!result.commit.state_written, "unknown geometry must not initialize");
    check(result.commit.kind == core::CommitKind::none, "and must not claim an initialization");
    check(!result.estimate.has_value(), "and must not fabricate a snapshot");
  }


  {
    Solver solver3(config);
    Tracker tracker3(config, solver3);
    auto no_support = geometry;
    for (auto & asset : no_support.catalog.definitions) asset.roi_support_points_m.clear();
    auto no_support_init = initialization;
    for (auto & rule : no_support_init.model_rules) rule.model.geometry.roi_support_points_m.clear();
    auto frame6 = make_frame(6, 1500);
    std::list<Armor> armors{make_armor(16, corners1)};
    const auto evidence = make_evidence(frame6.key, 16, corners1);
    const auto solved = solver3.solve_observations_checked(
      *observation::build_observation_batch(armors, evidence, frame6).batch, no_support);
    check(!solved.hypotheses.empty(), "missing ROI support still solves real image PnP");
    const auto result = tracker3.track_frame(armors, frame6, full_eligibility(), evidence,
      association, no_support, no_support_init, noise, identity_transform(frame6.key));
    check(result.commit.state_written && result.estimate,
      "missing ROI support still commits a legal PnP initialization");
    check(result.estimate && !core::evaluate_geometry_readiness(
      result.estimate->model.geometry, no_support).allow_predictive_projection,
      "the same geometry remains ineligible for predictive cropping");
  }
  std::printf("m05_track_frame_transaction: %d checks, %d failures\n", g_checks, g_failures);
  return g_failures == 0 ? 0 : 1;
}
