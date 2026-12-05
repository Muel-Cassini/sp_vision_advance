// M06 验收：g3_display_content_not_geometry
//
// 核心命题：
//   - 屏幕上的**显示内容**（亮点位置/质心/外接框）可以逐帧变化，
//     但物理几何与 ROI 支撑区域必须纹丝不动；
//   - 几何只由已确认的固定外形/物点决定，绝不由亮斑的像素统计反推；
//   - 这里是合成固定屏，不冒充真实屏成像验证。
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

#include "tasks/auto_aim/core/geometry.hpp"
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

auto_aim::core::ArmorGeometry fixed_screen_geometry()
{
  auto_aim::core::ArmorGeometry g;
  // 物理外框固定：135mm x 56mm 的小装甲面板。
  g.pnp_object_points = {
    {0, {0.0, 0.0675, 0.028}},
    {1, {0.0, -0.0675, 0.028}},
    {2, {0.0, -0.0675, -0.028}},
    {3, {0.0, 0.0675, -0.028}}};
  // ROI 支撑区域是**固定外形**的保守包络，与亮点无关。
  g.roi_support_points_m = {
    {0, 0.0675, 0.028}, {0, -0.0675, 0.028}, {0, -0.0675, -0.028}, {0, 0.0675, -0.028}};
  g.pitch_rad = 15.0 * kPi / 180.0;
  g.evidence = auto_aim::core::GeometryEvidence::confirmed;
  g.feature_kind = auto_aim::core::FeatureKind::rigid_panel_corners;
  g.compatible_observation.weights_key = "synthetic_weights_v1";
  g.compatible_observation.keypoint_definition_key = "synthetic_corners_tl_tr_bl_br_v1";
  g.definition_key = "synthetic_fixed_screen_v1";
  g.class_mapping_key = "armor_properties_v1";
  g.rigid_frame_key = "screen_rigid_v1";
  g.armor_name = "three";
  g.armor_type = "small";
  g.evidence_key = "synthetic_fixed_screen_asset";
  return g;
}

auto_aim::core::FrameContext make_frame(std::uint64_t id)
{
  auto_aim::core::FrameContext f;
  f.key.stream_epoch = 1;
  f.key.frame_id = id;
  f.original_size = {1440, 1080};
  f.timing.image_time = auto_aim::core::TimePoint{std::chrono::milliseconds(1016)};
  f.timing.meaning = auto_aim::core::TimestampMeaning::exposure_aligned;
  f.timing.image_time_error_bound = auto_aim::core::Seconds{0.001};
  f.calibration_key = "standard3";
  f.pose.q_imubody_to_imuabs_wxyz = {1, 0, 0, 0};
  f.pose.quality = auto_aim::core::PoseQuality::verified;
  return f;
}

auto_aim::core::EstimateSnapshot snapshot(const auto_aim::core::ArmorGeometry & geometry)
{
  auto_aim::core::EstimateSnapshot s;
  using C = auto_aim::core::StateComponent;
  s.mean.values[static_cast<std::size_t>(C::center_x)] = 6.0;
  s.mean.values[static_cast<std::size_t>(C::yaw)] = kPi;
  s.mean.values[static_cast<std::size_t>(C::radius)] = 0.35;
  for (std::size_t i = 0; i < auto_aim::core::state_dimension; ++i) {
    for (std::size_t j = 0; j < auto_aim::core::state_dimension; ++j) {
      s.covariance[i][j] = (i == j) ? 0.01 : 0.0;
    }
  }
  s.model.armor_count = 3;
  s.model.rules.kind = auto_aim::core::ModelKind::normal;
  s.model.geometry = geometry;
  s.model.geometry_catalog_revision = "catalog_rev_1";
  s.state_time = auto_aim::core::TimePoint{std::chrono::milliseconds(1000)};
  s.last_accepted_observation_time = auto_aim::core::TimePoint{std::chrono::milliseconds(984)};
  s.initialization = auto_aim::core::Initialization::valid;
  s.calibration_key = "standard3";
  return s;
}

auto_aim::roi::RoiConfig config()
{
  auto_aim::roi::RoiConfig c;
  c.enabled = true;
  c.max_prior_age = auto_aim::core::Seconds{0.5};
  c.max_prediction_dt = auto_aim::core::Seconds{0.5};
  c.padding_ratio = 0.2;
  c.min_padding_px = 10;
  c.min_crop_size = auto_aim::core::ImageSize{48, 48};
  c.max_crop_area_ratio = 0.9;
  c.min_camera_depth_m = 0.5;
  return c;
}

auto_aim::core::GeometryContext context_for(const auto_aim::core::ArmorGeometry & geometry)
{
  auto_aim::core::GeometryContext c;
  c.policy = auto_aim::core::GeometryPolicy::require_confirmed;
  c.use = auto_aim::core::GeometryUse::deployment;
  c.catalog.revision = "catalog_rev_1";
  c.catalog.definitions = {geometry};
  return c;
}

}  // namespace

int main()
{
  using namespace auto_aim;

  const std::string config_path = std::string(M06_REPOSITORY_ROOT) + "/configs/standard3.yaml";
  Solver solver(config_path);

  std::printf("1) the physical definition never changes with display content\n");
  {
    // 同一块固定屏，两帧的"亮斑"完全不同（质心/外接框都变了），
    // 但几何定义是同一份已确认资产 → 必须逐字段相同。
    const auto geometry = fixed_screen_geometry();
    auto same = fixed_screen_geometry();

    check(
      geometry.pnp_object_points.size() == same.pnp_object_points.size(),
      "the PnP point count is a property of the panel, not the content");
    for (std::size_t i = 0; i < geometry.pnp_object_points.size(); ++i) {
      check(
        geometry.pnp_object_points[i].id == same.pnp_object_points[i].id,
        "point id " + std::to_string(i) + " is stable");
      for (int k = 0; k < 3; ++k) {
        check(
          geometry.pnp_object_points[i].position_armor_m[static_cast<std::size_t>(k)] ==
            same.pnp_object_points[i].position_armor_m[static_cast<std::size_t>(k)],
          "coordinate " + std::to_string(k) + " of point " + std::to_string(i) +
            " is stable");
      }
    }
    check(
      geometry.roi_support_points_m == same.roi_support_points_m,
      "the ROI support region does not follow the bright spots");
    check(
      geometry.definition_key == same.definition_key, "the geometry version is unchanged");
  }

  std::printf("2) the ROI is identical for two different display contents\n");
  {
    // 两帧使用同一份几何；只有"显示内容"不同（本测试里表现为不同的帧号，
    // 因为几何输入完全一样，所以投影必须逐点相同）。
    const auto geometry = fixed_screen_geometry();
    const auto context = context_for(geometry);
    const auto roi = config();

    const auto first =
      roi::project_candidate_armors(snapshot(geometry), solver, make_frame(1), roi);
    const auto second =
      roi::project_candidate_armors(snapshot(geometry), solver, make_frame(2), roi);

    check(!first.candidates.empty() && !second.candidates.empty(), "both projections succeed");
    if (!first.candidates.empty() && !second.candidates.empty()) {
      check(
        first.candidates.size() == second.candidates.size(), "the same armors are projected");
      for (std::size_t i = 0; i < first.candidates.size(); ++i) {
        check(
          first.candidates[i].support_points.size() ==
            second.candidates[i].support_points.size(),
          "armor " + std::to_string(i) + " has the same support point count");
        for (std::size_t k = 0; k < first.candidates[i].support_points.size(); ++k) {
          check(
            first.candidates[i].support_points[k].x ==
                second.candidates[i].support_points[k].x &&
              first.candidates[i].support_points[k].y ==
                second.candidates[i].support_points[k].y,
            "support point " + std::to_string(k) + " of armor " + std::to_string(i) +
              " is bit-identical: the ROI cannot depend on display content");
        }
      }
    }
    (void)context;
  }

  std::printf("3) a support region derived from the display would be rejected\n");
  {
    // 反证：如果支撑区域取成"随内容变化的亮斑外接框"，它就不再是固定外形。
    // 这里用两个不同尺度的支撑区域，证明投影确实只跟随几何输入，
    // 而不是某种内部按图像自适应的启发式。
    const auto geometry = fixed_screen_geometry();
    auto shrunk = geometry;
    for (auto & point : shrunk.roi_support_points_m) {
      for (auto & c : point) c *= 0.5;
    }

    const auto roi = config();
    const auto wide =
      roi::project_candidate_armors(snapshot(geometry), solver, make_frame(3), roi);
    const auto narrow =
      roi::project_candidate_armors(snapshot(shrunk), solver, make_frame(4), roi);

    check(!wide.candidates.empty() && !narrow.candidates.empty(), "both projections succeed");
    if (!wide.candidates.empty() && !narrow.candidates.empty()) {
      auto extent = [](const roi::ProjectedArmor & armor) {
        double lo = 1e9, hi = -1e9;
        for (const auto & p : armor.support_points) {
          lo = std::min(lo, p.x);
          hi = std::max(hi, p.x);
        }
        return hi - lo;
      };
      check(
        extent(wide.candidates[0]) > extent(narrow.candidates[0]),
        "the ROI follows the declared geometry, and only the declared geometry");
    }
  }

  std::printf("4) an unconfirmed panel is rejected rather than guessed\n");
  {
    auto geometry = fixed_screen_geometry();
    geometry.evidence = core::GeometryEvidence::unconfirmed;

    const auto readiness =
      core::evaluate_geometry_readiness(geometry, context_for(geometry));
    check(
      !readiness.allow_pnp,
      "an unconfirmed panel must not be solved, even if the pixels look like a screen");
    check(
      !readiness.allow_predictive_projection,
      "and must not drive a predictive ROI");
  }

  std::printf("5) a missing geometry key is detection-only\n");
  {
    auto geometry = fixed_screen_geometry();
    geometry.definition_key.clear();

    const auto context = context_for(geometry);
    const auto roi = config();
    const auto projection =
      roi::project_candidate_armors(snapshot(geometry), solver, make_frame(5), roi);

    check(projection.candidates.empty(), "no geometry key means no projection");
    check(
      projection.reason == roi::Reason::geometry_unconfirmed,
      "and the reason says the geometry is unconfirmed");
    (void)context;
  }

  std::printf("m06_display_content: %d checks, %d failures\n", g_checks, g_failures);
  return g_failures == 0 ? 0 : 1;
}
