#ifndef PREDICTIVE_ROI_M08_TEST_SUPPORT_HPP
#define PREDICTIVE_ROI_M08_TEST_SUPPORT_HPP

// M08 测试共用的合成夹具。几何明确标为 synthetic_test_asset，
// 不代表新赛季屏幕结构；只用于验证数值/接口契约。

#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <string>

#include "tasks/auto_aim/core/estimate.hpp"
#include "tasks/auto_aim/roi/predictor.hpp"
#include "tasks/auto_aim/roi/uncertainty.hpp"
#include "tasks/auto_aim/solver.hpp"

namespace m08_test
{
constexpr double kPi = 3.14159265358979323846;

inline int & checks()
{
  static int value = 0;
  return value;
}

inline int & failures()
{
  static int value = 0;
  return value;
}

inline void check(bool ok, const std::string & what)
{
  ++checks();
  if (!ok) {
    ++failures();
    std::printf("FAIL %s\n", what.c_str());
  }
}

inline auto_aim::core::ArmorGeometry synthetic_geometry()
{
  auto_aim::core::ArmorGeometry g;
  g.pnp_object_points = {
    {0, {0.0, 0.0675, 0.028}},
    {1, {0.0, -0.0675, 0.028}},
    {2, {0.0, -0.0675, -0.028}},
    {3, {0.0, 0.0675, -0.028}}};
  // 支撑区域故意大于 PnP 物点：搜索包络不必等于检测角点。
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

inline auto_aim::core::FrameContext make_frame(std::uint64_t id)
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
  f.pose.image_reference_time = f.timing.image_time;
  f.pose.quality = auto_aim::core::PoseQuality::verified;
  return f;
}

inline auto_aim::core::EstimateSnapshot make_snapshot(
  double cx = 6.0, double cy = 0.0, double yaw = kPi)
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
  s.state_time = auto_aim::core::TimePoint{std::chrono::milliseconds(1016)};
  s.last_accepted_observation_time = auto_aim::core::TimePoint{std::chrono::milliseconds(984)};
  s.initialization = auto_aim::core::Initialization::valid;
  s.calibration_key = "standard3";
  return s;
}

inline auto_aim::roi::RoiConfig make_roi_config()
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

inline auto_aim::roi::UncertaintyConfig make_uncertainty_config()
{
  auto_aim::roi::UncertaintyConfig c;
  c.enabled = true;
  c.model = auto_aim::roi::BoundaryModel::conservative_envelope;
  c.minimum_model_margin_px = 3.0;
  c.switch_margin_px = 7.0;
  c.recovery_hold = auto_aim::core::Seconds{0.15};
  return c;
}

inline auto_aim::roi::ProjectionErrorBudget make_empty_budget()
{
  return auto_aim::roi::ProjectionErrorBudget{};
}

inline std::string solver_config_path()
{
  return std::string(M08_REPOSITORY_ROOT) + "/configs/standard3.yaml";
}

}  // namespace m08_test

#endif  // PREDICTIVE_ROI_M08_TEST_SUPPORT_HPP
