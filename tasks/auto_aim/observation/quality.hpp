#ifndef AUTO_AIM__OBSERVATION__QUALITY_HPP
#define AUTO_AIM__OBSERVATION__QUALITY_HPP
#include "types.hpp"
#include "tasks/auto_aim/roi/transform.hpp"

namespace auto_aim::observation
{
struct QualityRecord
{
  core::FrameKey key;
  ObservationId observation_id = 0;
  roi::FrameTransform transform;
  KeypointQuality localization;
  std::string weights_key, geometry_key, keypoint_definition_key;
  std::optional<double> independent_keypoint_error_px;
  // 逐观测输入变换是否属于本帧且自洽。false 时校准 R 必须拒绝；
  // 记录仍保留原始错误变换/帧键，不能用批次变换重新包装成合法来源。
  bool transform_source_valid = true;
  std::string transform_invalid_reason;
};
// 独立噪声校准的**最小误差模型载荷**。只有元数据布尔值不足以证明
// calibrated_measurement_R 是从真实误差模型得到的，必须给出数值载荷、
// 测量维顺序、坐标域和证据键；缺任何一项都保持 legacy R。
struct NoiseModelPayload
{
  std::string model_key, evidence_key;
  // 误差模型形式与版本必须冻结，不能只凭“独立验证过”的布尔值。
  // 当前支持的唯一形式是 4 维高斯测量协方差。
  std::string model_form, model_version;
  // 该载荷适用的标定/权重/几何范围，例如 "standard3/yolo11@640"。
  std::string applicability;
  // 例如 "yaw,pitch,distance,armor_yaw"，必须与 Measurement4 的顺序一致。
  std::string measurement_order;
  // 例如 "measurement_ypda"；不是相机系/世界系像素协方差。
  std::string covariance_frame;
  std::string units;
  // 模型声明的 4 维测量协方差。调用方可为单条观测携带更具体的
  // calibrated_measurement_R；两者都必须是半正定矩阵。
  Covariance4 measurement_covariance{};
};
struct NoiseCalibrationAsset
{
  std::string calibration_key, independent_dataset_key;
  core::ObservationDefinition definition;
  core::ImageSize network_size;
  bool independently_validated = false;
  // 真实载荷未就绪时保持空；空载荷一律拒绝启用校准。
  std::optional<NoiseModelPayload> payload;
};
struct NoiseConfig
{
  bool calibrated_noise_enabled = false;
  std::vector<NoiseCalibrationAsset> assets;
};
struct NoiseDecision
{
  Covariance4 measurement_R{};
  bool used_calibration = false;
  std::string calibration_key, fallback_reason;
};
// 4 维测量的原几何 R（唯一实现）：R00=R11=4e-3,
// R22=log(|wrap(armor_yaw - world_azimuth)|+1)+1,
// R33=log(|distance|+1)/200+9e-2。角度取**世界系**方位角 measurement[0]。
// 门控（associate_frame）与后验（apply_accepted_observations）必须共用这一份。
Covariance4 legacy_geometry_R(const PoseHypothesis & pose);
QualityRecord make_quality_record(
  const ImageDetection & detection, const roi::FrameTransform & transform,
  const core::ObservationDefinition & definition, const std::string & geometry_key,
  const core::FrameContext * frame = nullptr);
// 首阶段返回原几何R；无独立定位误差标定只记录质量，不用confidence构造方差。
// 启用后仍须尺寸/权重/点义匹配；退化/多解处不靠线性传播伪造小协方差。
// Bind only a unique validated asset matching this observation's real quality
// and network definition. Failed/ambiguous selection leaves the pose unchanged.
bool bind_noise_calibration(
  PoseHypothesis & pose, const QualityRecord & quality, const NoiseConfig & config);
NoiseDecision choose_measurement_noise(
  const PoseHypothesis & legacy_pose, const QualityRecord & quality, const NoiseConfig & config);
std::vector<std::string> validate_noise_assets(const NoiseConfig & config);
}  // namespace auto_aim::observation
#endif
