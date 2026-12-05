// M10：质量记录、原 R 回退与独立校准噪声门控。
//
// 默认路径必须与现有 `legacy_geometry_R` 逐项一致，不因 ROI/关联改造而重调参。
// 没有独立标定数据时只记录质量、明确回退原因；confidence 永远不当作像素方差。
#include "quality.hpp"

#include "tasks/auto_aim/core/psd.hpp"

#include <algorithm>
#include <cmath>
#include <set>
#include <string>

#include "tools/math_tools.hpp"

namespace auto_aim::observation
{
namespace
{
bool finite(double v) { return std::isfinite(v); }

bool finite_matrix4(const Covariance4 & matrix)
{
  for (const auto & row : matrix) {
    for (double value : row) {
      if (!finite(value)) return false;
    }
  }
  return true;
}

}  // namespace

// 4 维测量的旧几何 R：**唯一实现**。
// 原 Target::update_ypda 与 association 门控/后验都必须调用这一份，
// 不允许各处自己再写一份公式（早期两份副本曾在相机系/世界系上分叉）。
Covariance4 legacy_geometry_R(const PoseHypothesis & pose)
{
  // 原 Target::update_ypda 用的是**世界系**方位角：
  //   center_yaw = atan2(xyz_in_world.y, xyz_in_world.x)
  // Solver 已把该方位角写入 measurement[0]（ypd[0]），装甲 yaw 在 measurement[3]。
  // 早期实现误用了相机系 atan2(t.y, t.x)，在云台/相机不同姿态下会算出不同 R。
  const double armor_yaw = pose.measurement[3];
  const double center_yaw = pose.measurement[0];
  const double delta_angle = tools::limit_rad(armor_yaw - center_yaw);

  Covariance4 R{};
  R[0][0] = 4e-3;
  R[1][1] = 4e-3;
  R[2][2] = std::log(std::abs(delta_angle) + 1) + 1;
  R[3][3] = std::log(std::abs(pose.measurement[2]) + 1) / 200 + 9e-2;
  return R;
}

namespace
{

bool symmetric_positive_semidefinite4(const Covariance4 & matrix)
{
  // 对称 + 特征值下界；只查对角非负会把 [[1,2],[2,1]] 当成合法协方差。
  return core::is_positive_semidefinite(matrix, 1e-9);
}

bool same_size(const core::ImageSize & a, const core::ImageSize & b)
{
  return a.width == b.width && a.height == b.height;
}

// 一次真实预处理必须能由 crop/resized/padding/scale 反推出来：
// scale 与整数 resize 结果一致、padding 恰好补齐网络输入、裁剪在原图内。
// 只有网络尺寸为正不足以证明这真是一次合法裁剪。
bool valid_frame_transform(const roi::FrameTransform & transform)
{
  if (!finite(transform.scale_x) || !finite(transform.scale_y)) return false;
  if (transform.original_size.width <= 0 || transform.original_size.height <= 0) return false;
  if (transform.crop.width <= 0 || transform.crop.height <= 0) return false;
  if (transform.crop.x < 0 || transform.crop.y < 0) return false;
  if (
    transform.crop.x + transform.crop.width > transform.original_size.width ||
    transform.crop.y + transform.crop.height > transform.original_size.height) {
    return false;
  }
  if (transform.network_size.width <= 0 || transform.network_size.height <= 0) return false;
  if (transform.resized_size.width <= 0 || transform.resized_size.height <= 0) return false;
  if (
    transform.resized_size.width > transform.network_size.width ||
    transform.resized_size.height > transform.network_size.height) {
    return false;
  }
  if (
    transform.pad_left < 0 || transform.pad_top < 0 || transform.pad_right < 0 ||
    transform.pad_bottom < 0) {
    return false;
  }
  if (
    transform.pad_left + transform.resized_size.width + transform.pad_right !=
    transform.network_size.width) {
    return false;
  }
  if (
    transform.pad_top + transform.resized_size.height + transform.pad_bottom !=
    transform.network_size.height) {
    return false;
  }
  if (transform.scale_x <= 0 || transform.scale_y <= 0) return false;
  const double expected_x =
    static_cast<double>(transform.resized_size.width) / transform.crop.width;
  const double expected_y =
    static_cast<double>(transform.resized_size.height) / transform.crop.height;
  constexpr double tolerance = 1e-9;
  return std::abs(transform.scale_x - expected_x) <= tolerance &&
         std::abs(transform.scale_y - expected_y) <= tolerance;
}

// 载荷门控：只有非空标识 + 明确的测量顺序/坐标域/单位 + PSD 数值矩阵
// 才算真实误差模型。一个 bool 字段不能替代这些。
bool valid_payload(const NoiseModelPayload & payload, std::string & reason)
{
  if (payload.model_key.empty()) {
    reason = "noise_payload_missing_model_key";
    return false;
  }
  if (payload.evidence_key.empty()) {
    reason = "noise_payload_missing_evidence_key";
    return false;
  }
  if (payload.model_form != "gaussian_measurement_covariance") {
    reason = "noise_payload_unsupported_model_form";
    return false;
  }
  if (payload.model_version.empty()) {
    reason = "noise_payload_missing_model_version";
    return false;
  }
  if (payload.applicability.empty()) {
    reason = "noise_payload_missing_applicability";
    return false;
  }
  if (payload.measurement_order != "yaw,pitch,distance,armor_yaw") {
    reason = "noise_payload_unsupported_measurement_order";
    return false;
  }
  if (payload.covariance_frame != "measurement_ypda") {
    reason = "noise_payload_unsupported_covariance_frame";
    return false;
  }
  if (payload.units != "rad,m") {
    reason = "noise_payload_unsupported_units";
    return false;
  }
  if (!finite_matrix4(payload.measurement_covariance)) {
    reason = "noise_payload_covariance_non_finite";
    return false;
  }
  if (!core::is_positive_semidefinite(payload.measurement_covariance, 1e-9)) {
    reason = "noise_payload_covariance_not_psd";
    return false;
  }
  return true;
}

std::optional<double> independent_error_from_quality(const KeypointQuality & quality)
{
  // 只有四个角点都有显式标定协方差、且记录带有标定键时才给出一个可追溯的
  // 误差尺度；任何一项缺失都保持 nullopt，不用 confidence 或单点值补齐。
  if (quality.error_calibration_key.empty()) return std::nullopt;

  double maximum_variance = 0;
  for (const auto & covariance : quality.calibrated_covariances) {
    if (!covariance.has_value()) return std::nullopt;
    // 逐角点协方差必须整体半正定：正对角但负相关的矩阵不是协方差。
    if (!core::is_positive_semidefinite(*covariance, 1e-9)) return std::nullopt;
    const double a = (*covariance)[0][0];
    const double d = (*covariance)[1][1];
    if (!finite(a) || !finite(d)) return std::nullopt;
    maximum_variance = std::max(maximum_variance, std::max(a, d));
  }
  return std::sqrt(maximum_variance);
}

bool same_frame_key(const core::FrameKey & a, const core::FrameKey & b)
{
  return a.stream_epoch == b.stream_epoch && a.frame_id == b.frame_id;
}

const NoiseCalibrationAsset * find_matching_asset(
  const PoseHypothesis & pose, const QualityRecord & quality, const NoiseConfig & config,
  std::string & reason)
{
  if (!config.calibrated_noise_enabled) {
    reason = "calibrated_noise_disabled";
    return nullptr;
  }
  if (config.assets.empty()) {
    reason = "no_calibration_asset";
    return nullptr;
  }
  // 逐观测变换自身错帧/不自洽时，不能借批次变换或资产尺寸把它包装成合法校准。
  if (!quality.transform_source_valid) {
    reason = quality.transform_invalid_reason.empty() ? "quality_transform_source_invalid"
                                                      : quality.transform_invalid_reason;
    return nullptr;
  }
  // 即使调用方直接构造 QualityRecord，噪声门控也必须自己能验证变换自洽，
  // 不能只凭 network_size > 0 就接受一个 crop/scale/padding 互相矛盾的表。
  if (!valid_frame_transform(quality.transform)) {
    reason = "quality_transform_inconsistent";
    return nullptr;
  }
  // 质量记录必须就是这条观测、这个几何：不能把别的检测的质量借给当前位姿。
  if (quality.observation_id == 0 || quality.observation_id != pose.observation_id) {
    reason = "quality_observation_mismatch";
    return nullptr;
  }
  if (
    quality.geometry_key.empty() || pose.geometry_key.empty() ||
    quality.geometry_key != pose.geometry_key) {
    reason = "quality_geometry_mismatch";
    return nullptr;
  }
  if (!same_frame_key(quality.key, quality.transform.key)) {
    reason = "quality_transform_frame_mismatch";
    return nullptr;
  }
  if (quality.weights_key.empty() || quality.keypoint_definition_key.empty()) {
    reason = "quality_missing_weight_or_keypoint_binding";
    return nullptr;
  }
  if (quality.transform.network_size.width <= 0 || quality.transform.network_size.height <= 0) {
    reason = "quality_missing_network_size";
    return nullptr;
  }

  const NoiseCalibrationAsset * selected = nullptr;
  std::string payload_reason = "noise_payload_missing";
  for (const auto & asset : config.assets) {
    if (!pose.noise_calibration_key.empty() && pose.noise_calibration_key != asset.calibration_key)
      continue;
    if (!asset.independently_validated) continue;
    if (
      asset.definition.weights_key != quality.weights_key ||
      asset.definition.keypoint_definition_key != quality.keypoint_definition_key) {
      continue;
    }
    if (!same_size(asset.network_size, quality.transform.network_size)) continue;
    if (asset.calibration_key.empty() || asset.independent_dataset_key.empty()) continue;
    if (!asset.payload.has_value()) continue;
    if (!valid_payload(*asset.payload, payload_reason)) continue;

    if (selected) {
      reason = "ambiguous_noise_calibration_assets";
      return nullptr;
    }
    selected = &asset;
  }
  if (selected) {
    reason.clear();
    return selected;
  }

  reason = payload_reason == "noise_payload_missing"
             ? "no_matching_validated_calibration_asset"
             : payload_reason;
  return nullptr;
}

}  // namespace

QualityRecord make_quality_record(
  const ImageDetection & detection, const roi::FrameTransform & transform,
  const core::ObservationDefinition & definition, const std::string & geometry_key,
  const core::FrameContext * frame)
{
  QualityRecord record;
  // 逐观测变换一旦存在就是该观测自己的真实来源；缺省才使用批次级变换。
  // 不能用主检测器变换覆盖一个错帧/损坏的局部来源，否则错误来源会被洗白。
  record.transform = detection.input_transform.has_value() ? *detection.input_transform
                                                           : transform;
  record.key = record.transform.key;
  record.observation_id = detection.id;
  record.localization = detection.quality;

  const auto invalidate = [&record](const char * reason) {
    record.transform_source_valid = false;
    record.transform_invalid_reason = reason;
  };
  if (frame != nullptr) {
    if (
      record.transform.key.stream_epoch != frame->key.stream_epoch ||
      record.transform.key.frame_id != frame->key.frame_id) {
      invalidate("quality_transform_frame_mismatch");
    } else if (
      frame->original_size.width > 0 && frame->original_size.height > 0 &&
      !same_size(record.transform.original_size, frame->original_size)) {
      invalidate("quality_transform_original_size_mismatch");
    }
  } else if (
    detection.input_transform.has_value() &&
    (transform.key.stream_epoch != 0 || transform.key.frame_id != 0) &&
    !same_frame_key(record.transform.key, transform.key)) {
    // 直接调用没有 FrameContext 时，至少用批次变换的帧键核对逐观测来源。
    invalidate("quality_transform_frame_mismatch");
  }
  if (record.transform_source_valid && !valid_frame_transform(record.transform)) {
    invalidate("quality_transform_inconsistent");
  }

  // 权重/点义来自本帧真实检测定义，不从旧配置或全局当前值补写。
  record.weights_key = definition.weights_key;
  record.geometry_key = geometry_key;
  record.keypoint_definition_key = definition.keypoint_definition_key;
  record.independent_keypoint_error_px = independent_error_from_quality(detection.quality);
  return record;
}

std::vector<std::string> validate_noise_assets(const NoiseConfig & config)
{
  std::vector<std::string> issues;

  if (!config.calibrated_noise_enabled) return issues;

  if (config.assets.empty()) {
    issues.push_back(
      "calibrated noise is enabled but no NoiseCalibrationAsset is declared; "
      "the legacy geometry R remains the only valid choice");
    return issues;
  }

  std::set<std::string> calibration_keys;
  std::size_t validated = 0;

  for (const auto & asset : config.assets) {
    if (asset.calibration_key.empty()) {
      issues.push_back("noise calibration asset has no calibration_key");
    } else if (!calibration_keys.insert(asset.calibration_key).second) {
      issues.push_back(
        "duplicate noise calibration_key '" + asset.calibration_key + "'");
    }

    if (asset.independent_dataset_key.empty()) {
      issues.push_back(
        "noise calibration asset '" + asset.calibration_key +
        "' has no independent dataset key");
    }
    if (
      asset.definition.weights_key.empty() ||
      asset.definition.keypoint_definition_key.empty()) {
      issues.push_back(
        "noise calibration asset '" + asset.calibration_key +
        "' does not bind weights and keypoint definition");
    }
    if (asset.network_size.width <= 0 || asset.network_size.height <= 0) {
      issues.push_back(
        "noise calibration asset '" + asset.calibration_key +
        "' has a non-positive network size");
    }
    if (!asset.independently_validated) {
      issues.push_back(
        "noise calibration asset '" + asset.calibration_key +
        "' is not independently validated; a metadata flag alone is not calibration");
    } else if (!asset.payload.has_value()) {
      issues.push_back(
        "noise calibration asset '" + asset.calibration_key +
        "' has no error-model payload; a validated flag alone is not calibration");
    } else {
      std::string payload_reason;
      if (!valid_payload(*asset.payload, payload_reason)) {
        issues.push_back(
          "noise calibration asset '" + asset.calibration_key +
          "' has an invalid error-model payload: " + payload_reason);
      } else {
        ++validated;
      }
    }
  }

  if (validated == 0) {
    issues.push_back(
      "no independently validated noise calibration asset is available; "
      "refusing to enable calibrated noise");
  }

  return issues;
}

bool bind_noise_calibration(
  PoseHypothesis & pose, const QualityRecord & quality, const NoiseConfig & config)
{
  if (!config.calibrated_noise_enabled || !validate_noise_assets(config).empty()) return false;
  std::string reason;
  const auto * asset = find_matching_asset(pose, quality, config, reason);
  if (!asset) return false;
  // Never replace an explicit key with another asset. Ambiguous automatic
  // selection fails closed; no selection depends on vector order.
  pose.noise_calibration_key = asset->calibration_key;
  return true;
}

NoiseDecision choose_measurement_noise(
  const PoseHypothesis & legacy_pose, const QualityRecord & quality, const NoiseConfig & config)
{
  NoiseDecision decision;
  const Covariance4 fallback = legacy_geometry_R(legacy_pose);
  decision.measurement_R = fallback;
  decision.used_calibration = false;

  // 默认路径：逐项沿用旧几何 R，不因质量记录存在而改变。
  if (!config.calibrated_noise_enabled) {
    decision.fallback_reason = "calibrated_noise_disabled";
    return decision;
  }

  const auto issues = validate_noise_assets(config);
  if (!issues.empty()) {
    decision.fallback_reason = issues.front();
    return decision;
  }

  // 来源门控在姿态键之前：即使上一步没有绑定成功，也要明确报告
  // 逐观测变换错帧/不自洽，而不是把它误报成“姿态缺标定键”。
  if (!quality.transform_source_valid) {
    decision.fallback_reason = quality.transform_invalid_reason.empty()
                                 ? "quality_transform_source_invalid"
                                 : quality.transform_invalid_reason;
    return decision;
  }
  if (!valid_frame_transform(quality.transform)) {
    decision.fallback_reason = "quality_transform_inconsistent";
    return decision;
  }

  if (legacy_pose.noise_calibration_key.empty()) {
    decision.fallback_reason = "pose_has_no_calibration_key";
    return decision;
  }

  std::string reason;
  const NoiseCalibrationAsset * asset =
    find_matching_asset(legacy_pose, quality, config, reason);
  if (asset == nullptr) {
    const bool known_key = std::any_of(config.assets.begin(), config.assets.end(),
      [&](const auto & item) { return item.calibration_key == legacy_pose.noise_calibration_key; });
    decision.fallback_reason = !known_key ? "pose_calibration_key_mismatch" :
      (reason.empty() ? "no_matching_calibration_asset" : reason);
    return decision;
  }

  if (legacy_pose.noise_calibration_key != asset->calibration_key) {
    decision.fallback_reason = "pose_calibration_key_mismatch";
    return decision;
  }

  // 退化检查：非正距离、非正最小角点深度或非有限重投影都不能靠线性化放行。
  if (!finite(legacy_pose.measurement[2]) || legacy_pose.measurement[2] <= 0) {
    decision.fallback_reason = "degenerate_distance";
    return decision;
  }
  if (!finite(legacy_pose.minimum_corner_depth_m) || legacy_pose.minimum_corner_depth_m <= 0) {
    decision.fallback_reason = "degenerate_corner_depth";
    return decision;
  }
  if (!finite(legacy_pose.reprojection_error_px)) {
    decision.fallback_reason = "non_finite_reprojection";
    return decision;
  }

  // 单条观测可携带更具体的 R；否则使用该资产已校验的模型载荷。
  // 两者都必须经过同一 PSD 门控，且绝不混用别的资产的协方差。
  const Covariance4 & calibrated = legacy_pose.calibrated_measurement_R.has_value()
                                     ? *legacy_pose.calibrated_measurement_R
                                     : asset->payload->measurement_covariance;
  if (!finite_matrix4(calibrated)) {
    decision.fallback_reason = "calibrated_R_non_finite";
    return decision;
  }
  if (!symmetric_positive_semidefinite4(calibrated)) {
    decision.fallback_reason = "calibrated_R_not_psd";
    return decision;
  }

  decision.measurement_R = calibrated;
  decision.used_calibration = true;
  decision.calibration_key = asset->calibration_key;
  decision.fallback_reason.clear();
  return decision;
}

}  // namespace auto_aim::observation
