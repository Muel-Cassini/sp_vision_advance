#ifndef AUTO_AIM__ROI__TYPES_HPP
#define AUTO_AIM__ROI__TYPES_HPP
#include "tasks/auto_aim/core/frame.hpp"
namespace auto_aim::roi
{
// V1 路径的别名；跨模块类型的唯一正式定义在 core。
using core::Clock;
using core::TimePoint;
using core::Seconds;
using core::FrameId;
using core::FrameKey;
using core::ImageSize;
using core::CropRect;
using core::PixelPoint;
using core::PixelBox;
using core::FrameTiming;
using core::AlignedPose;
using core::FrameContext;
using core::ArmorGeometry;
using core::ArmorPose;
using core::ExecutionProfile;
enum class DetectionMode { upstream_reference, full_search, predicted_roi, expanded_roi, periodic_full, skip };
enum class Reason
{
  none, roi_disabled, upstream_profile, empty_image, duplicate_frame, out_of_order_frame,
  no_snapshot, tracker_not_stable, invalid_target, missing_observation_time,
  negative_prediction_dt, stale_prior, state_diverged, stale_pose, pose_unavailable,
  unverified_time_alignment, calibration_mismatch, target_generation_changed,
  invalid_projection, no_projectable_candidates, invalid_roi, excessive_roi_area,
  sustained_miss, periodic_search_due, unsupported_backend, invalid_configuration,
  frame_mismatch, invalid_transform, invalid_detection_geometry, inconsistent_feedback,
  stream_changed, state_update_forbidden, geometry_unconfirmed, geometry_definition_mismatch,
  missing_roi_support, unsupported_refinement
};
struct ProjectedArmor
{
  std::size_t model_index = 0;
  std::string geometry_key;
  // 搜索支撑投影不是检测角点；不能转换成 ObservationBatch。
  std::vector<PixelPoint> support_points;
  std::vector<double> camera_depth_m;
};
struct ProjectionResult
{
  FrameKey key;
  std::uint64_t target_generation = 0;
  std::string geometry_catalog_revision;
  std::vector<ProjectedArmor> candidates;
  std::vector<std::size_t> rejected_indices;
  Reason reason = Reason::none;
};
struct RoiBoundsResult
{
  FrameKey key;
  std::optional<CropRect> crop;
  Reason reason = Reason::none;
};
}
#endif
