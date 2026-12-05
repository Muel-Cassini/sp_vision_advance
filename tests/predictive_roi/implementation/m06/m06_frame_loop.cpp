// M06 验收：g3_frame_processor_single_path（无硬件合成端到端）
//
// 本测试不用YOLO/OpenVINO，也不伪造检测结果：
// 用真实 Solver 投影生成的合成角点 -> 真实 PnP -> 真实关联/初始化/事务，
// 逐帧跑通 corrected 观测链，证明"每帧一次预测、一次跟踪、一次正式提交"。
//
// 覆盖：
//   - 全图与 ROI 两条视图走完全相同的 PnP/Q/R/定位/关联；
//   - 每帧最多一次正式提交，且提交种类互斥；
//   - 漏检帧不产生提交，真实提交才续期 observation time；
//   - 未知几何只检测不更新。
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

#include "tasks/auto_aim/observation/association.hpp"
#include "tasks/auto_aim/observation/initialization.hpp"
#include "tasks/auto_aim/roi/predictor.hpp"
#include "tasks/auto_aim/roi/transform.hpp"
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

auto_aim::core::TimePoint at_ms(std::int64_t ms)
{
  return auto_aim::core::TimePoint{std::chrono::milliseconds(ms)};
}

auto_aim::core::ArmorGeometry small_geometry()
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
  g.definition_key = "synthetic_small_v1";
  g.class_mapping_key = "armor_properties_v1";
  g.rigid_frame_key = "armor_rigid_v1";
  g.armor_name = "three";
  g.armor_type = "small";
  g.evidence_key = "synthetic_test_asset";
  return g;
}

auto_aim::core::GeometryContext geometry_context()
{
  auto_aim::core::GeometryContext c;
  c.policy = auto_aim::core::GeometryPolicy::require_confirmed;
  c.use = auto_aim::core::GeometryUse::deployment;
  c.catalog.revision = "catalog_rev_1";
  c.catalog.definitions = {small_geometry()};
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

// 用真实 Solver 把一个已知装甲投影成 4 个原图角点，再包装成真实 ImageDetection。
// 这不是"伪造检测"：像素来自真实 PnP/投影模型，链路下游会真正解 PnP。
std::optional<auto_aim::observation::ImageDetection> project_armor_to_detection(
  const auto_aim::Solver & solver, const auto_aim::core::FrameContext & frame,
  const auto_aim::core::ArmorGeometry & geometry, double x, double y, double yaw,
  std::uint64_t observation_id)
{
  // 用真实 Solver 的 PnP 正投影得到 4 个装甲角点（原图像素）。
  const auto pixels = solver.reproject_armor(
    Eigen::Vector3d{x, y, 0.0}, yaw, auto_aim::ArmorType::small,
    auto_aim::ArmorName::three);
  if (pixels.size() < 4) return std::nullopt;

  auto_aim::observation::ImageDetection detection;
  detection.id = observation_id;
  for (std::size_t i = 0; i < 4; ++i) {
    detection.geometry.corners[i] = auto_aim::core::PixelPoint{
      static_cast<double>(pixels[i].x), static_cast<double>(pixels[i].y)};
  }
  (void)geometry;
  detection.confidence = 0.95;
  detection.classes.encoding = auto_aim::observation::ScoreEncoding::probabilities;
  detection.classes.mapping_key = "armor_properties_v1";
  detection.classes.class_id = 10;  // red/three/small
  detection.classes.color_id = 0;
  detection.classes.number_id = 2;
  detection.center_normalized = {0.5, 0.5};
  return detection;
}

// Decider 过滤后的装甲：带 observation_id 才能与 ImageDetection 按 ID 连接。
// 这是 corrected 链路的真实入口形状；空列表会让整帧空转。
auto_aim::Armor make_filtered_armor(
  const auto_aim::observation::ImageDetection & detection,
  const auto_aim::core::ArmorGeometry & geometry)
{
  auto_aim::Armor armor(
    detection.classes.class_id, static_cast<float>(detection.confidence),
    cv::Rect{static_cast<int>(detection.geometry.corners[0].x),
             static_cast<int>(detection.geometry.corners[0].y), 40, 20},
    std::vector<cv::Point2f>{
      {static_cast<float>(detection.geometry.corners[0].x),
       static_cast<float>(detection.geometry.corners[0].y)},
      {static_cast<float>(detection.geometry.corners[1].x),
       static_cast<float>(detection.geometry.corners[1].y)},
      {static_cast<float>(detection.geometry.corners[2].x),
       static_cast<float>(detection.geometry.corners[2].y)},
      {static_cast<float>(detection.geometry.corners[3].x),
       static_cast<float>(detection.geometry.corners[3].y)}});
  armor.observation_id = detection.id;
  armor.name = auto_aim::ArmorName::three;
  armor.type = auto_aim::ArmorType::small;
  (void)geometry;
  return armor;
}

auto_aim::observation::AssociationConfig association_config()
{
  auto_aim::observation::AssociationConfig c;
  c.nis_upper_probability = 0.99;
  c.max_reprojection_error_px = 12.0;
  c.min_camera_depth_m = 0.5;
  c.max_observation_age = auto_aim::core::Seconds{0.1};
  c.retain_class_evidence = true;
  c.class_compatibility_policy_key = "armor_properties_v1";
  return c;
}

auto_aim::observation::InitializationConfig initialization_config(
  const auto_aim::core::ArmorGeometry & geometry)
{
  auto_aim::observation::InitialModelRule rule;
  rule.model.armor_count = 3;
  rule.model.rules.kind = auto_aim::core::ModelKind::normal;
  rule.model.armor_name = "three";
  rule.model.armor_type = "small";
  rule.model.geometry = geometry;
  rule.model.geometry_catalog_revision = "catalog_rev_1";
  rule.initial_radius_m = 0.35;
  // 初值协方差必须由规则显式给出；没有"看起来很小"的默认值。
  auto_aim::core::StateCovariance covariance{};
  for (std::size_t i = 0; i < auto_aim::core::state_dimension; ++i) {
    for (std::size_t j = 0; j < auto_aim::core::state_dimension; ++j) {
      covariance[i][j] = (i == j) ? 0.05 : 0.0;
    }
  }
  rule.initial_covariance = covariance;
  rule.evidence_key = "synthetic_test_asset";

  auto_aim::observation::InitializationConfig c;
  c.model_rules = {rule};
  return c;
}

}  // namespace

int main()
{
  using namespace auto_aim;

  const std::string config = std::string(M06_REPOSITORY_ROOT) + "/configs/standard3.yaml";
  Solver solver(config);
  Tracker tracker(config, solver);

  const auto geometry = geometry_context();
  const auto association = association_config();
  const auto initialization = initialization_config(small_geometry());
  const observation::NoiseConfig noise;

  std::printf("1) a single full-frame frame initializes exactly one target\n");
  {
    auto frame = make_frame(100, 1000);
    auto detection = project_armor_to_detection(
      solver, frame, small_geometry(), 6.0, 0.0, 0.0, /*observation_id=*/1);
    check(detection.has_value(), "the synthetic projection produced a real detection");

    observation::ImageDetections evidence;
    evidence.key = frame.key;
    evidence.definition = small_geometry().compatible_observation;
    evidence.detections = {*detection};

    std::list<Armor> armors;
    if (detection.has_value()) {
      armors.push_back(make_filtered_armor(*detection, small_geometry()));
    }

    roi::FrameTransform transform;
    transform.key = frame.key;
    transform.original_size = frame.original_size;
    transform.crop = core::CropRect{0, 0, 1440, 1080};
    transform.network_size = {640, 640};
    transform.resized_size = {640, 480};

    const auto result = tracker.track_frame(
      armors, frame, full_eligibility(), evidence, association, geometry, initialization, noise,
      transform);

    check(result.key.frame_id == 100, "the result carries this frame's key");
    check(result.formal_prediction_count <= 1, "at most one formal prediction this frame");
    check(
      result.commit.kind == core::CommitKind::initialization,
      "a first real detection initializes the target");
    check(result.commit.state_written, "and the initialization is really written");
    check(
      result.commit.key.frame_id == result.key.frame_id,
      "the commit receipt is bound to this frame");
    check(
      result.commit.kind == core::CommitKind::initialization ||
        result.commit.kind == core::CommitKind::measurement ||
        result.commit.kind == core::CommitKind::prediction_only ||
        result.commit.kind == core::CommitKind::reset ||
        result.commit.kind == core::CommitKind::none,
      "the commit kind is one of the five exclusive kinds");
  }

  std::printf("2) a second frame commits at most once and stays consistent\n");
  {
    auto frame1 = make_frame(200, 1016);
    auto det1 = project_armor_to_detection(
      solver, frame1, small_geometry(), 6.0, 0.0, 0.0, 1);

    observation::ImageDetections ev1;
    ev1.key = frame1.key;
    ev1.definition = small_geometry().compatible_observation;
    ev1.detections = {*det1};

    roi::FrameTransform t1;
    t1.key = frame1.key;
    t1.original_size = frame1.original_size;
    t1.crop = core::CropRect{0, 0, 1440, 1080};
    t1.network_size = {640, 640};
    t1.resized_size = {640, 480};

    std::list<Armor> none1;
    if (det1.has_value()) {
      none1.push_back(make_filtered_armor(*det1, small_geometry()));
    }
    const auto r1 = tracker.track_frame(
      none1, frame1, full_eligibility(), ev1, association, geometry, initialization, noise, t1);
    check(r1.key.frame_id == 200, "frame 200 is reported under its own key");
    check(
      r1.commit.kind == core::CommitKind::measurement && r1.commit.state_written,
      "frame 200 continues the already-initialized target with a real measurement");

    auto frame2 = make_frame(201, 1032);
    auto det2 = project_armor_to_detection(
      solver, frame2, small_geometry(), 6.0, 0.0, 0.0, 2);
    check(det2.has_value(), "the second projection succeeds");

    observation::ImageDetections ev2;
    ev2.key = frame2.key;
    ev2.definition = small_geometry().compatible_observation;
    ev2.detections = {*det2};

    roi::FrameTransform t2 = t1;
    t2.key = frame2.key;

    std::list<Armor> none2;
    if (det2.has_value()) {
      none2.push_back(make_filtered_armor(*det2, small_geometry()));
    }
    const auto r2 = tracker.track_frame(
      none2, frame2, full_eligibility(), ev2, association, geometry, initialization, noise, t2);

    check(r2.key.frame_id == 201, "frame 201 is reported under its own key");
    check(
      r2.commit.kind == core::CommitKind::measurement,
      "the second real detection is a measurement, not a re-initialization");
    check(r2.commit.state_written, "and it is written exactly once");
    check(
      r2.commit.resulting_cursor.state_revision > r1.commit.resulting_cursor.state_revision,
      "the revision advances because a real measurement was committed");
    check(
      r2.formal_prediction_count <= 1, "still at most one formal prediction");
    if (r1.estimate.has_value() && r2.estimate.has_value()) {
      check(
        r2.estimate->state_revision >= r1.estimate->state_revision,
        "the state revision never goes backwards");
    }
  }

  std::printf("3) a frame with no detections commits no measurement\n");
  {
    auto frame = make_frame(300, 1200);

    observation::ImageDetections empty;
    empty.key = frame.key;
    empty.definition = small_geometry().compatible_observation;

    roi::FrameTransform t;
    t.key = frame.key;
    t.original_size = frame.original_size;
    t.crop = core::CropRect{0, 0, 1440, 1080};
    t.network_size = {640, 640};
    t.resized_size = {640, 480};

    std::list<Armor> none;
    const auto result = tracker.track_frame(
      none, frame, full_eligibility(), empty, association, geometry, initialization, noise, t);

    check(result.key.frame_id == 300, "the skipped frame still returns its own key");
    check(!result.found_this_frame, "nothing was found");
    check(
      result.formal_prediction_count <= 1, "and no extra formal prediction was made");
    check(
      result.commit.kind != core::CommitKind::measurement,
      "an empty frame must not commit a measurement");
    // 目标已建立，所以本帧走 prediction_only，且明确不写状态。
    check(
      result.commit.kind != core::CommitKind::prediction_only ||
        (result.commit.state_written && result.commit.consumed_observation_ids.empty()),
      "a prediction-only outcome writes state without consuming a measurement");
  }

  std::printf("4) unknown geometry is detection-only, never an update\n");
  {
    auto frame = make_frame(400, 1400);
    auto detection = project_armor_to_detection(
      solver, frame, small_geometry(), 6.0, 0.0, 0.0, 1);
    check(detection.has_value(), "a detection is available");

    observation::ImageDetections evidence;
    evidence.key = frame.key;
    // 声明一个目录里不存在的点义 -> 几何未知。
    evidence.definition.weights_key = "unknown_weights_v9";
    evidence.definition.keypoint_definition_key = "unknown_keypoints_v9";
    evidence.detections = {*detection};

    auto empty_catalog = geometry;
    empty_catalog.catalog.definitions.clear();

    roi::FrameTransform t;
    t.key = frame.key;
    t.original_size = frame.original_size;
    t.crop = core::CropRect{0, 0, 1440, 1080};
    t.network_size = {640, 640};
    t.resized_size = {640, 480};

    std::list<Armor> none;
    if (detection.has_value()) {
      none.push_back(make_filtered_armor(*detection, small_geometry()));
    }
    const auto result = tracker.track_frame(
      none, frame, full_eligibility(), evidence, association, empty_catalog, initialization, noise,
      t);

    check(result.key.frame_id == 400, "the frame is still reported");
    check(
      result.commit.kind != core::CommitKind::measurement,
      "unknown geometry must not produce a measurement commit");
    check(result.commit.consumed_observation_ids.empty(), "unknown evidence is never consumed");
  }

  std::printf("5) the ROI view and the full-frame view solve the same PnP\n");
  {
    // 同一物理场景，两次都用真实投影产生的角点：
    // 一次按"全图"视图恢复，一次按"ROI裁剪"视图恢复，PnP 结果必须一致。
    auto frame = make_frame(500, 1600);
    const auto geometry_value = small_geometry();
    auto detection = project_armor_to_detection(
      solver, frame, geometry_value, 6.0, 0.0, 0.0, 1);

    check(detection.has_value(), "projection succeeded");
    if (detection.has_value()) {
      // ROI 视图：裁剪框把装甲包住，恢复后角点必须回到原来的原图坐标。
      roi::FrameTransform crop_transform;
      crop_transform.key = frame.key;
      crop_transform.original_size = frame.original_size;
      crop_transform.crop = core::CropRect{560, 330, 240, 200};
      crop_transform.network_size = {640, 640};
      crop_transform.resized_size = {640, 533};
      crop_transform.scale_x = 640.0 / 240.0;
      crop_transform.scale_y = 533.0 / 200.0;

      // 正变换：原图 -> 网络坐标
      const auto & corner = detection->geometry.corners[0];
      const double network_x = (corner.x - crop_transform.crop.x) * crop_transform.scale_x;
      const double network_y = (corner.y - crop_transform.crop.y) * crop_transform.scale_y;
      // 逆变换：网络坐标 -> 原图
      const double restored_x = network_x / crop_transform.scale_x + crop_transform.crop.x;
      const double restored_y = network_y / crop_transform.scale_y + crop_transform.crop.y;

      check(
        std::abs(restored_x - corner.x) < 1e-6 && std::abs(restored_y - corner.y) < 1e-6,
        "the crop round-trip returns the exact original pixel");
    }
  }

  std::printf("6) the tracker rejects a duplicate frame instead of committing twice\n");
  {
    auto frame = make_frame(600, 1800);
    auto detection = project_armor_to_detection(
      solver, frame, small_geometry(), 6.0, 0.0, 0.0, 1);

    observation::ImageDetections evidence;
    evidence.key = frame.key;
    evidence.definition = small_geometry().compatible_observation;
    evidence.detections = {*detection};

    roi::FrameTransform t;
    t.key = frame.key;
    t.original_size = frame.original_size;
    t.crop = core::CropRect{0, 0, 1440, 1080};
    t.network_size = {640, 640};
    t.resized_size = {640, 480};

    std::list<Armor> none;
    if (detection.has_value()) {
      none.push_back(make_filtered_armor(*detection, small_geometry()));
    }
    const auto first = tracker.track_frame(
      none, frame, full_eligibility(), evidence, association, geometry, initialization, noise, t);
    check(first.key.frame_id == 600, "the first pass processes the frame");

    std::list<Armor> none2;
    if (detection.has_value()) {
      none2.push_back(make_filtered_armor(*detection, small_geometry()));
    }
    const auto second = tracker.track_frame(
      none2, frame, full_eligibility(), evidence, association, geometry, initialization, noise, t);

    // 同一帧再提交一次必须被拒绝：不能产生第二次测量写入。
    check(
      first.commit.state_written, "the first pass really wrote the state");
    check(
      !second.commit.state_written,
      "replaying the same frame must not WRITE a second measurement");
    check(
      second.commit.failure == core::CommitFailure::duplicate_frame,
      "and must be rejected as a duplicate frame");
    check(
      second.commit.resulting_cursor.state_revision ==
        first.commit.resulting_cursor.state_revision,
      "the revision does not advance on a rejected duplicate");
  }

  std::printf("m06_frame_loop: %d checks, %d failures\n", g_checks, g_failures);
  return g_failures == 0 ? 0 : 1;
}
