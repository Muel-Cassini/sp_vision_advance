// M06 验收：g3_invalid_roi_fallback / g3_support_region_feature_independence
//              g3_unknown_geometry_full_search
//
// 核心命题：
//   - ROI 必须包含**所有**候选的固定支撑点，不能只框当前瞄准那一块；
//   - 支撑区域是搜索包络，不是检测角点，二者可以不同；
//   - 非法/过大/越界/全在画面外一律回全图，不猜一个"差不多"的框。
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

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

auto_aim::core::ArmorGeometry synthetic_geometry()
{
  auto_aim::core::ArmorGeometry g;
  g.pnp_object_points = {
    {0, {0.0, 0.0675, 0.028}},
    {1, {0.0, -0.0675, 0.028}},
    {2, {0.0, -0.0675, -0.028}},
    {3, {0.0, 0.0675, -0.028}}};
  // 支撑区域**故意大于** PnP 物点：搜索包络不必等于检测角点。
  g.roi_support_points_m = {
    {0, 0.12, 0.06}, {0, -0.12, 0.06}, {0, -0.12, -0.06}, {0, 0.12, -0.06}};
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

auto_aim::core::EstimateSnapshot make_snapshot(double cx, double cy, double yaw = kPi)
{
  auto_aim::core::EstimateSnapshot s;
  using C = auto_aim::core::StateComponent;
  s.mean.values[static_cast<std::size_t>(C::center_x)] = cx;
  s.mean.values[static_cast<std::size_t>(C::center_y)] = cy;
  s.mean.values[static_cast<std::size_t>(C::center_z)] = 0.0;
  s.mean.values[static_cast<std::size_t>(C::yaw)] = yaw;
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
  s.model.geometry = synthetic_geometry();
  s.model.geometry_catalog_revision = "catalog_rev_1";
  s.target_generation = 1;
  s.state_revision = 3;
  s.state_time = auto_aim::core::TimePoint{std::chrono::milliseconds(1000)};
  s.last_accepted_observation_time = auto_aim::core::TimePoint{std::chrono::milliseconds(984)};
  s.initialization = auto_aim::core::Initialization::valid;
  s.calibration_key = "standard3";
  return s;
}

auto_aim::roi::RoiConfig make_config()
{
  auto_aim::roi::RoiConfig c;
  c.enabled = true;
  c.max_prior_age = auto_aim::core::Seconds{0.5};
  c.max_prediction_dt = auto_aim::core::Seconds{0.5};
  c.padding_ratio = 0.2;
  c.min_padding_px = 10;
  c.min_crop_size = auto_aim::core::ImageSize{48, 48};
  c.max_crop_area_ratio = 0.8;
  c.min_camera_depth_m = 0.5;
  return c;
}

}  // namespace

int main()
{
  using namespace auto_aim;

  const std::string config = std::string(M06_REPOSITORY_ROOT) + "/configs/standard3.yaml";
  Solver solver(config);
  const auto roi = make_config();

  std::printf("1) all candidate armors are projected, not just the aimed one\n");
  {
    const auto snapshot = make_snapshot(6.0, 0.0);
    const auto frame = make_frame(1);

    const auto projection = roi::project_candidate_armors(snapshot, solver, frame, roi);

    check(projection.reason == roi::Reason::none, "projection succeeds on a legal target");
    check(
      projection.candidates.size() == 3,
      "all three armors of the model are projected, got " +
        std::to_string(projection.candidates.size()));

    for (const auto & candidate : projection.candidates) {
      check(!candidate.support_points.empty(), "each candidate has support points");
      check(
        candidate.support_points.size() == candidate.camera_depth_m.size(),
        "and one depth per support point");
      check(candidate.geometry_key == "synthetic_small_v1", "and the geometry key is bound");
      for (double depth : candidate.camera_depth_m) {
        check(depth > 0.5, "and every support point is beyond the minimum depth");
      }
    }
  }

  std::printf("2) the support region is NOT the detection corners\n");
  {
    const auto frame = make_frame(2);

    auto narrow = synthetic_geometry();
    narrow.roi_support_points_m = {
      {0, 0.0675, 0.028}, {0, -0.0675, 0.028}, {0, -0.0675, -0.028}, {0, 0.0675, -0.028}};
    auto wider = synthetic_geometry();

    auto narrow_snapshot = make_snapshot(6.0, 0.0);
    narrow_snapshot.model.geometry = narrow;
    auto wider_snapshot = make_snapshot(6.0, 0.0);
    wider_snapshot.model.geometry = wider;

    const auto narrow_projection =
      roi::project_candidate_armors(narrow_snapshot, solver, frame, roi);
    const auto wider_projection =
      roi::project_candidate_armors(wider_snapshot, solver, frame, roi);

    check(
      !narrow_projection.candidates.empty() && !wider_projection.candidates.empty(),
      "both projections succeed");

    if (!narrow_projection.candidates.empty() && !wider_projection.candidates.empty()) {
      auto extent = [](const roi::ProjectedArmor & armor) {
        double min_x = 1e9, max_x = -1e9;
        for (const auto & p : armor.support_points) {
          min_x = std::min(min_x, p.x);
          max_x = std::max(max_x, p.x);
        }
        return max_x - min_x;
      };
      check(
        extent(wider_projection.candidates[0]) > extent(narrow_projection.candidates[0]),
        "a larger declared support region projects to a larger ROI extent; "
        "the envelope is independent of the detection corners");
    }
  }

  std::printf("3) unknown geometry produces no projection at all\n");
  {
    auto snapshot = make_snapshot(6.0, 0.0);
    snapshot.model.geometry.definition_key.clear();

    const auto projection = roi::project_candidate_armors(snapshot, solver, make_frame(3), roi);
    check(projection.candidates.empty(), "no geometry key means no candidates");
    check(
      projection.reason == roi::Reason::geometry_unconfirmed,
      "and the reason is geometry_unconfirmed");
  }

  std::printf("4) unknown pitch means no projection (never a default mount angle)\n");
  {
    auto snapshot = make_snapshot(6.0, 0.0);
    snapshot.model.geometry.pitch_rad.reset();

    const auto projection = roi::project_candidate_armors(snapshot, solver, make_frame(4), roi);
    check(projection.candidates.empty(), "no pitch means no projection");
    check(
      projection.reason == roi::Reason::geometry_unconfirmed,
      "and it is reported as unconfirmed geometry");
  }

  std::printf("5) the ROI bounds contain every candidate's support points\n");
  {
    const auto snapshot = make_snapshot(6.0, 0.0);
    const auto frame = make_frame(5);
    const auto projection = roi::project_candidate_armors(snapshot, solver, frame, roi);

    const auto bounds = roi::build_roi_bounds(projection, frame, core::Seconds{0.032}, roi);

    check(bounds.crop.has_value(), "a legal projection yields a crop");
    if (bounds.crop.has_value()) {
      const auto & crop = *bounds.crop;
      for (const auto & candidate : projection.candidates) {
        for (const auto & point : candidate.support_points) {
          const bool inside = point.x >= crop.x && point.x <= crop.x + crop.width &&
                              point.y >= crop.y && point.y <= crop.y + crop.height;
          check(
            inside, "every support point must be inside the ROI, otherwise armor switching "
                    "would leave the crop");
        }
      }
      check(crop.x >= 0 && crop.y >= 0, "the crop starts inside the image");
      check(
        crop.x + crop.width <= frame.original_size.width &&
          crop.y + crop.height <= frame.original_size.height,
        "and ends inside the image");
    }
  }

  std::printf("6) an empty projection produces no crop\n");
  {
    roi::ProjectionResult empty;
    empty.key = make_frame(6).key;
    empty.reason = roi::Reason::invalid_projection;

    const auto frame = make_frame(6);
    const auto bounds = roi::build_roi_bounds(empty, frame, core::Seconds{0}, roi);
    check(!bounds.crop.has_value(), "no candidates means no crop");
    check(bounds.reason == roi::Reason::invalid_projection, "and the reason is carried through");
  }

  std::printf("7) an excessive area ratio falls back to full frame\n");
  {
    const auto snapshot = make_snapshot(6.0, 0.0);
    const auto frame = make_frame(7);
    const auto projection = roi::project_candidate_armors(snapshot, solver, frame, roi);

    auto tight = roi;
    tight.max_crop_area_ratio = 0.001;

    const auto bounds = roi::build_roi_bounds(projection, frame, core::Seconds{0}, tight);
    check(!bounds.crop.has_value(), "an oversized ROI is refused");
    check(bounds.reason == roi::Reason::excessive_roi_area, "and reported as excessive_roi_area");
  }

  std::printf("8) missing padding configuration is refused, not defaulted\n");
  {
    const auto snapshot = make_snapshot(6.0, 0.0);
    const auto frame = make_frame(8);
    const auto projection = roi::project_candidate_armors(snapshot, solver, frame, roi);

    auto no_padding = roi;
    no_padding.padding_ratio.reset();

    const auto bounds = roi::build_roi_bounds(projection, frame, core::Seconds{0}, no_padding);
    check(!bounds.crop.has_value(), "an unconfigured padding ratio must not be guessed");
    check(bounds.reason == roi::Reason::invalid_configuration, "and must be reported");
  }

  std::printf("9) miss duration expands the ROI by real elapsed time\n");
  {
    const auto snapshot = make_snapshot(6.0, 0.0);
    const auto frame = make_frame(9);
    const auto projection = roi::project_candidate_armors(snapshot, solver, frame, roi);

    auto with_expansion = roi;
    with_expansion.max_crop_area_ratio = 1.0;
    with_expansion.miss_expansion_px_per_second = 500.0;

    const auto fresh = roi::build_roi_bounds(projection, frame, core::Seconds{0.0}, with_expansion);
    const auto stale = roi::build_roi_bounds(projection, frame, core::Seconds{0.2}, with_expansion);

    check(fresh.crop.has_value() && stale.crop.has_value(), "both bounds are produced");
    if (fresh.crop.has_value() && stale.crop.has_value()) {
      check(
        stale.crop->width >= fresh.crop->width, "a longer miss must not shrink the ROI");
      check(
        stale.crop->width > fresh.crop->width || stale.crop->height > fresh.crop->height,
        "and must actually expand it (500px/s * 0.2s = 100px)");
    }
  }

  std::printf("10) minimum crop size is enforced\n");
  {
    const auto snapshot = make_snapshot(6.0, 0.0);
    const auto frame = make_frame(10);
    const auto projection = roi::project_candidate_armors(snapshot, solver, frame, roi);

    auto large_minimum = roi;
    large_minimum.min_crop_size = core::ImageSize{300, 220};
    large_minimum.max_crop_area_ratio = 1.0;

    const auto bounds = roi::build_roi_bounds(projection, frame, core::Seconds{0}, large_minimum);
    check(bounds.crop.has_value(), "a crop is produced");
    if (bounds.crop.has_value()) {
      check(
        bounds.crop->width >= 300 || bounds.crop->x == 0 ||
          bounds.crop->x + bounds.crop->width == frame.original_size.width,
        "the crop is widened toward the minimum size");
      check(
        bounds.crop->height >= 220 || bounds.crop->y == 0 ||
          bounds.crop->y + bounds.crop->height == frame.original_size.height,
        "in both dimensions");
    }
  }

  std::printf("11) missing depth limit is a configuration error, not a guess\n");
  {
    auto no_depth = roi;
    no_depth.min_camera_depth_m.reset();

    const auto snapshot = make_snapshot(6.0, 0.0);
    const auto projection =
      roi::project_candidate_armors(snapshot, solver, make_frame(11), no_depth);
    check(projection.candidates.empty(), "without a depth limit no projection is produced");
    check(
      projection.reason == roi::Reason::invalid_configuration,
      "and the reason is invalid_configuration");
  }

  std::printf("12) a target behind the camera is not projectable\n");
  {
    const auto snapshot = make_snapshot(-8.0, 0.0);
    const auto projection = roi::project_candidate_armors(snapshot, solver, make_frame(12), roi);
    check(
      projection.candidates.empty(), "a target behind the camera must not produce support points");
    check(
      projection.reason == roi::Reason::invalid_projection,
      "and the reason is invalid_projection");
  }

  std::printf("13) a failed model produces no candidates\n");
  {
    auto snapshot = make_snapshot(6.0, 0.0);
    snapshot.model.rules.kind = core::ModelKind::unknown;

    const auto projection = roi::project_candidate_armors(snapshot, solver, make_frame(13), roi);
    check(projection.candidates.empty(), "an unknown model kind yields nothing");
    check(
      projection.reason == roi::Reason::invalid_target,
      "and is reported as an invalid target");
  }

  std::printf("m06_roi_bounds: %d checks, %d failures\n", g_checks, g_failures);
  return g_failures == 0 ? 0 : 1;
}
