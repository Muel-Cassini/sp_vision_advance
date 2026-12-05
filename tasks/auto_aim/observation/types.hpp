#ifndef AUTO_AIM__OBSERVATION__TYPES_HPP
#define AUTO_AIM__OBSERVATION__TYPES_HPP
#include "tasks/auto_aim/core/frame.hpp"

namespace auto_aim::observation
{
using ObservationId = std::uint64_t;
using Covariance2 = std::array<std::array<double, 2>, 2>;
using Measurement4 = std::array<double, 4>;
using Covariance4 = std::array<std::array<double, 4>, 4>;
enum class ScoreEncoding { unavailable, logits, probabilities };
// 新路径默认仅使用实际定位输出；灯条修正必须显式匹配已核实的旧特征定义。
enum class CornerRefinementPolicy { detector_only, legacy_lightbar };
struct ClassEvidence
{
  ScoreEncoding encoding = ScoreEncoding::unavailable;
  std::vector<double> class_values, color_values, number_values;
  std::string mapping_key;
  int class_id = -1, color_id = -1, number_id = -1;
};
struct KeypointQuality
{
  std::array<std::optional<Covariance2>, 4> calibrated_covariances;
  std::optional<double> blur_indicator;
  bool touches_crop_boundary = false;
  // 未标定不以 confidence 填协方差；第一轮仍使用原几何 R。
  std::string error_calibration_key;
};
struct DetectionGeometry
{
  // 现有 v5/v11 的四点适配载荷；不默认代表屏幕外框，更不是轴对齐检测框四角。
  std::array<core::PixelPoint, 4> corners;
  core::PixelBox box;
  core::PixelPoint center;
};
struct ImageFeaturePoint
{
  core::GeometryPointId id = 0;
  core::PixelPoint position;
  bool valid = false;
  std::optional<Covariance2> calibrated_covariance;
};
struct NetworkDetection
{
  ObservationId id = 0;
  DetectionGeometry geometry;
  double confidence = 0;
  ClassEvidence classes;
};
struct ImageDetection
{
  ObservationId id = 0;
  DetectionGeometry geometry;
  core::PixelPoint center_normalized;
  double confidence = 0;
  ClassEvidence classes;
  std::optional<int> business_priority; // assigned from the final business-filtered Armor
  KeypointQuality quality;
  // 只能来自真实定位或已核实四点适配；缺点保持缺失，禁止以预测点补齐。
  // 多点检测器尚无资产/解码实现，不能仅凭此容器宣称已支持点阵多点。
  std::vector<ImageFeaturePoint> physical_points;
  // 修正前网络角点也按原图保存，便于比较角点修正是否引入偏差。
  std::optional<std::array<core::PixelPoint, 4>> detector_corners_original;
  // 产生该观测的真实网络输入变换。主检测批次的观测可留空，表示沿用批次级变换；
  // 局部定位按观测裁剪/缩放，必须逐条保存，否则质量记录会绑定错误的网络尺寸。
  std::optional<core::FrameTransform> input_transform;
};
struct NetworkDetections
{
  core::FrameKey key;
  core::ObservationDefinition definition;
  std::vector<NetworkDetection> detections;
};
struct ImageDetections
{
  core::FrameKey key;
  core::ObservationDefinition definition;
  std::vector<ImageDetection> detections;
};
// 只来自真实检测/原图角点修正；没有从预测角点构造此批次的接口。
struct ObservationBatch
{
  core::FrameContext frame;
  core::ObservationDefinition definition;
  std::vector<ImageDetection> observations;
};
enum class Rejection
{
  none, frame_mismatch, duplicate_id, invalid_geometry, unresolved_class,
  pose_unavailable, pnp_failed, negative_depth, non_finite_pose,
  reprojection_rejected, innovation_rejected, unmatched, duplicate_model_index,
  stale_observation, invalid_covariance, generation_mismatch, update_failed,
  geometry_unconfirmed, geometry_definition_mismatch, unknown_point_correspondence,
  unsupported_refinement
};
struct GeometryResolution
{
  ObservationId observation_id = 0;
  std::optional<core::ArmorGeometry> geometry;
  core::GeometryReadiness readiness;
  Rejection reason = Rejection::geometry_unconfirmed;
};
struct PoseHypothesis
{
  ObservationId observation_id = 0;
  std::size_t hypothesis_id = 0;
  // 当前 yaw/pitch/distance/armor_yaw 观测，角度差必须环绕。
  Measurement4 measurement{};
  // 保留完整解，不能只输出 yaw 而丢失多解诊断/投影所需的位姿。
  std::array<double, 3> translation_camera_m{};
  std::array<double, 4> q_armor_to_camera_wxyz{1, 0, 0, 0};
  Covariance4 legacy_geometry_R{};
  std::optional<Covariance4> calibrated_measurement_R;
  std::string noise_calibration_key;
  double reprojection_error_px = 0, minimum_corner_depth_m = 0;
  std::string geometry_key;
};
struct RejectedObservation { ObservationId observation_id = 0; Rejection reason = Rejection::none; };
struct PoseSolveResult
{
  core::FrameKey key;
  std::vector<PoseHypothesis> hypotheses;
  std::vector<RejectedObservation> rejected;
  std::vector<GeometryResolution> geometry_resolutions;
};
}  // namespace auto_aim::observation
#endif
