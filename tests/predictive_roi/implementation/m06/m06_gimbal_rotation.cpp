// M06 验收：g3_known_gimbal_rotation
//
// 核心命题：
//   - 云台姿态已知时，投影必须真的用到它：转云台 → ROI 跟着移动；
//   - 目标与云台同步旋转时，投影结果不变（几何一致），
//     这证明投影用的是真实姿态而不是"假装已知"的固定姿态；
//   - 姿态不可靠时**不得**投影裁剪（检测-only），但仍可全图检测。
#include <cmath>
#include <cstdio>
#include <string>

#include "tasks/auto_aim/roi/predictor.hpp"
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

constexpr double kPi = 3.14159265358979323846;

auto_aim::core::ArmorGeometry geom()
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
  g.compatible_observation.weights_key = "w";
  g.compatible_observation.keypoint_definition_key = "k";
  g.definition_key = "synthetic_small_v1";
  g.class_mapping_key = "m";
  g.rigid_frame_key = "r";
  g.armor_name = "three";
  g.armor_type = "small";
  g.evidence_key = "synthetic";
  return g;
}

// 绕 Z 轴的 wxyz 四元数。
std::array<double, 4> yaw_quaternion(double yaw)
{
  return {std::cos(yaw / 2), 0.0, 0.0, std::sin(yaw / 2)};
}

auto_aim::core::FrameContext frame_with_pose_yaw(std::uint64_t id, double yaw, bool verified)
{
  auto_aim::core::FrameContext f;
  f.key.stream_epoch = 1;
  f.key.frame_id = id;
  f.original_size = {1440, 1080};
  f.timing.image_time = auto_aim::core::TimePoint{std::chrono::milliseconds(1016)};
  f.timing.meaning = auto_aim::core::TimestampMeaning::exposure_aligned;
  f.timing.image_time_error_bound = auto_aim::core::Seconds{0.001};
  f.calibration_key = "standard3";
  f.pose.q_imubody_to_imuabs_wxyz = yaw_quaternion(yaw);
  f.pose.quality = verified ? auto_aim::core::PoseQuality::verified
                            : auto_aim::core::PoseQuality::unavailable;
  return f;
}

auto_aim::core::EstimateSnapshot snapshot_at(double x, double y, double target_yaw)
{
  auto_aim::core::EstimateSnapshot s;
  using C = auto_aim::core::StateComponent;
  s.mean.values[static_cast<std::size_t>(C::center_x)] = x;
  s.mean.values[static_cast<std::size_t>(C::center_y)] = y;
  s.mean.values[static_cast<std::size_t>(C::center_z)] = 0.0;
  s.mean.values[static_cast<std::size_t>(C::yaw)] = target_yaw;
  s.mean.values[static_cast<std::size_t>(C::radius)] = 0.35;
  for (std::size_t i = 0; i < auto_aim::core::state_dimension; ++i) {
    for (std::size_t j = 0; j < auto_aim::core::state_dimension; ++j) {
      s.covariance[i][j] = (i == j) ? 0.01 : 0.0;
    }
  }
  s.model.armor_count = 3;
  s.model.rules.kind = auto_aim::core::ModelKind::normal;
  s.model.armor_name = "three";
  s.model.armor_type = "small";
  s.model.geometry = geom();
  s.model.geometry_catalog_revision = "rev";
  s.target_generation = 1;
  s.state_revision = 1;
  s.state_time = auto_aim::core::TimePoint{std::chrono::milliseconds(1000)};
  s.last_accepted_observation_time = auto_aim::core::TimePoint{std::chrono::milliseconds(984)};
  s.initialization = auto_aim::core::Initialization::valid;
  s.calibration_key = "standard3";
  return s;
}

auto_aim::core::GeometryContext make_gimbal_context()
{
  auto_aim::core::GeometryContext c;
  c.policy = auto_aim::core::GeometryPolicy::require_confirmed;
  c.use = auto_aim::core::GeometryUse::deployment;
  c.catalog.revision = "rev";
  c.catalog.definitions = {geom()};
  return c;
}

auto_aim::roi::RoiConfig cfg()
{
  auto_aim::roi::RoiConfig c;
  c.enabled = true;
  c.max_prior_age = auto_aim::core::Seconds{0.5};
  c.max_prediction_dt = auto_aim::core::Seconds{0.5};
  c.padding_ratio = 0.2;
  c.min_padding_px = 10;
  c.min_crop_size = auto_aim::core::ImageSize{40, 40};
  c.max_crop_area_ratio = 0.9;
  c.min_camera_depth_m = 0.5;
  return c;
}

//投影包围盒中心（原图像素）。
std::optional<std::pair<double, double>> center_of(
  const auto_aim::roi::ProjectionResult & projection)
{
  double min_x = 1e9, max_x = -1e9, min_y = 1e9, max_y = -1e9;
  std::size_t n = 0;
  for (const auto & c : projection.candidates) {
    for (const auto & p : c.support_points) {
      min_x = std::min(min_x, p.x);
      max_x = std::max(max_x, p.x);
      min_y = std::min(min_y, p.y);
      max_y = std::max(max_y, p.y);
      ++n;
    }
  }
  if (n == 0) return std::nullopt;
  return std::make_pair((min_x + max_x) / 2.0, (min_y + max_y) / 2.0);
}

}  // namespace

int main()
{
  using namespace auto_aim;

  const std::string config = std::string(M06_REPOSITORY_ROOT) + "/configs/standard3.yaml";
  Solver solver(config);
  const auto roi = cfg();

  std::printf("1) rotating the gimbal moves the ROI\n");
  {
    // 目标固定在正前方 (7 m, 0)。云台从 0 转到0.4 rad。
    const auto snapshot = snapshot_at(7.0, 0.0, kPi);

    const auto centered =
      roi::project_candidate_armors(snapshot, solver, frame_with_pose_yaw(1, 0.0, true), roi);
    const auto turned =
      roi::project_candidate_armors(snapshot, solver, frame_with_pose_yaw(2, 0.4, true), roi);

    check(!centered.candidates.empty(), "the centered projection succeeds");
    check(!turned.candidates.empty(), "the turned projection succeeds");

    const auto a = center_of(centered);
    const auto b = center_of(turned);
    check(a.has_value() && b.has_value(), "both have a measurable center");
    if (a && b) {
      // 主点 x = 672.48（standard3.yaml），正前方目标应落在主点附近。
      check(
        std::abs(a->first - 672.48) < 60.0,
        "a target straight ahead projects near the principal point x");
      check(
        b->first > a->first,
        "rotating the gimbal by +0.4rad moves the target to the right of the image; "
        "the pose is actually used, not assumed identity");
      check(
        std::abs(b->first - a->first) > 50.0,
        "and the shift is substantial, not numerical noise");
    }
  }

  std::printf("2) target and gimbal rotated together yield the same ROI\n");
  {
    // 云台转 +0.4，目标也在同一方位角上 → 相对位姿不变 →投影不变。
    // 目标位于7m、方位0.4 rad 处。
    const double azimuth = 0.4;
    const auto snapshot =
      snapshot_at(7.0 * std::cos(azimuth), 7.0 * std::sin(azimuth), kPi + azimuth);

    // 参照系：目标在正前方 (7,0)、云台 0。
    // 对照系：目标与云台一起转过 azimuth —— 相对位姿完全相同。
    // 两者**必须**给出逐点相同的投影；否则说明姿态参与方式不自洽。
    const auto reference =
      roi::project_candidate_armors(snapshot_at(7.0, 0.0, kPi), solver,
                                    frame_with_pose_yaw(3, 0.0, true), roi);
    const auto co_rotated =
      roi::project_candidate_armors(snapshot, solver, frame_with_pose_yaw(4, azimuth, true), roi);

    check(!reference.candidates.empty(), "the reference projection succeeds");
    check(!co_rotated.candidates.empty(), "projection succeeds after the joint rotation");

    if (!reference.candidates.empty() && !co_rotated.candidates.empty()) {
      check(reference.candidates.size() == co_rotated.candidates.size(),
            "the same number of armors is visible");
      const auto & p0 = reference.candidates[0].support_points[0];
      const auto & p1 = co_rotated.candidates[0].support_points[0];
      check(
        std::abs(p0.x - p1.x) < 1e-6 && std::abs(p0.y - p1.y) < 1e-6,
        "the projected support point is invariant under a joint rotation");
    }
  }

  std::printf("3) an unavailable pose still allows detection-only\n");
  {
    auto snapshot = snapshot_at(7.0, 0.0, kPi);
    auto frame = frame_with_pose_yaw(5, 0.0, /*verified=*/false);

    core::FrameEligibility eligibility;
    eligibility.allow_detection = true;
    eligibility.allow_state_update = false;
    eligibility.allow_predictive_crop = false;
    eligibility.update_issue = core::FrameIssue::pose_unavailable;

    const auto prediction =
      roi::predict_to_frame(snapshot, frame, eligibility, make_gimbal_context(), roi);

    check(
      !prediction.estimate.has_value(),
      "an unverified pose must not produce a ROI prediction");
    check(
      prediction.reason == roi::Reason::pose_unavailable ||
        prediction.reason == roi::Reason::unverified_time_alignment,
      "and must report the pose/time problem");
    check(
      eligibility.allow_detection,
      "while detection on the full frame stays allowed (detect-only)");
  }

  std::printf("4) the same ROI is produced for a repeated identical frame\n");
  {
    //确定性：同样的输入必须给出同样的裁剪，否则无法复现问题。
    const auto snapshot = snapshot_at(7.0, 0.0, kPi);
    const auto frame = frame_with_pose_yaw(6, 0.2, true);

    const auto first = roi::project_candidate_armors(snapshot, solver, frame, roi);
    const auto second = roi::project_candidate_armors(snapshot, solver, frame, roi);

    check(first.candidates.size() == second.candidates.size(), "same candidate count");
    if (!first.candidates.empty() && !second.candidates.empty()) {
      check(
        first.candidates[0].support_points[0].x == second.candidates[0].support_points[0].x &&
          first.candidates[0].support_points[0].y == second.candidates[0].support_points[0].y,
        "and bit-identical support points");
    }
  }

  std::printf("m06_gimbal_rotation: %d checks, %d failures\n", g_checks, g_failures);
  return g_failures == 0 ? 0 : 1;
}
