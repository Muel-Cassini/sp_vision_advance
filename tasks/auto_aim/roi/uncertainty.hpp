#ifndef AUTO_AIM__ROI__UNCERTAINTY_HPP
#define AUTO_AIM__ROI__UNCERTAINTY_HPP
#include "predictor.hpp"

namespace auto_aim::roi
{
enum class BoundaryModel { conservative_envelope, calibrated_linearized };
struct UncertaintyConfig
{
  bool enabled = false;
  BoundaryModel model = BoundaryModel::conservative_envelope;
  std::optional<double> minimum_model_margin_px, sigma_multiplier, switch_margin_px;
  std::optional<Seconds> recovery_hold;
};
struct ProjectionErrorBudget
{
  std::optional<std::array<std::array<double, 6>, 6>> camera_pose_covariance;
  std::optional<double> image_time_variance_s2;
  std::optional<double> bounded_pose_angle_rad, bounded_translation_m;
  std::optional<Seconds> bounded_time_error;
  std::string evidence_key;
  bool joint_error_model_validated = false;
};
struct PixelSupportUncertainty
{
  std::size_t model_index = 0, support_index = 0;
  std::optional<std::array<std::array<double, 2>, 2>> covariance_px2;
  double conservative_margin_px = 0;
};
struct BoundaryAssessment
{
  FrameKey key;
  std::vector<PixelSupportUncertainty> supports;
  bool probability_coverage_supported = false;
  Reason reason = Reason::none;
  std::string error_model_key;
};
// G4声明：状态P、可取得的姿态/时间误差传播到原图支撑点；缺项不能当作零误差。
// 无完整误差模型时仅保守包络，保留模型偏差下限，绝不输出概率覆盖保证。
BoundaryAssessment assess_projection_uncertainty(
  const core::EstimateSnapshot & estimate, const Solver & solver, const FrameContext & frame,
  const ProjectionResult & projection, const ProjectionErrorBudget & errors,
  const UncertaintyConfig & config);
// 装甲切换/漏检独立保守扩张；小P不代表新外观识别可靠。非法/过大仍回全图。
RoiBoundsResult expand_uncertain_bounds(
  const RoiBoundsResult & base, const ProjectionResult & projection,
  const BoundaryAssessment & uncertainty, const FrameContext & frame,
  bool armor_switch_or_model_mismatch, const RoiConfig & roi, const UncertaintyConfig & config);
std::vector<ConfigIssue> validate_uncertainty_config(const UncertaintyConfig & config);
}  // namespace auto_aim::roi
#endif
