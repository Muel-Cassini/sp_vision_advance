// M08：可回退的不确定性 ROI 边界。
//
// 本文件只做两件事：
//   1. 把“已经公开的误差来源”（状态 P、帧姿态 6 维协方差、图像时刻方差/包络）
//      数值传播到本帧的原图固定支撑点；
//   2. 在 G3 固定 ROI 的基础上做保守扩张，并再次执行边界/面积/预算检查。
//
// 明确不做：
//   - 缺姿态/时间/模型证据时把误差当作 0；
//   - 用 confidence、检测框四角或预测点冒充协方差；
//   - 在缺少联合误差模型时输出概率覆盖保证；
//   - 用不确定性修复坏姿态、未知物点或非法投影。
#include "uncertainty.hpp"
#include "crop_bounds.hpp"

#include "tasks/auto_aim/core/psd.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <string>
#include <vector>

#include "tasks/auto_aim/core/estimate.hpp"
#include "tasks/auto_aim/solver.hpp"
#include "tools/math_tools.hpp"

namespace auto_aim::roi
{
namespace
{
constexpr double kFiniteTolerance = 1e-9;

using Covariance2 = std::array<std::array<double, 2>, 2>;

// 6 维相机姿态误差的显式约定。M00 尚未冻结外部资产顺序时，只有调用方
// 声明 joint_error_model_validated=true 才使用它；输出 error_model_key 会
// 把该约定原样写回，避免“填了一个 6x6 却不知道每个分量是什么”。
//
//   [0..2] rotation: left-multiplied rotation vector on R_imubody_to_imuabs,
//           i.e. R' = Exp(delta) * R, delta in imuabs frame, unit rad.
//   [3..5] translation: world/gimbal translation, added to the camera origin,
//           expressed as a shift of world points by -delta, unit m.
constexpr const char * kPoseCovarianceOrder =
  "pose6=rotvec_imuabs_left(rad),translation_world(m)";

bool finite(double v) { return std::isfinite(v); }

bool finite_point(const PixelPoint & p) { return finite(p.x) && finite(p.y); }

double diagonal_of(const ImageSize & size)
{
  return std::sqrt(
    static_cast<double>(size.width) * size.width +
    static_cast<double>(size.height) * size.height);
}

// 半正定判定统一走 core/psd.hpp：对称 + 特征值下界，允许奇异，
// 拒绝"正对角但负特征值"的不定矩阵。这里不再重复一套弱检查。
bool symmetric_positive_semidefinite(
  const std::array<std::array<double, 6>, 6> & matrix, std::size_t, double tolerance)
{
  return core::is_positive_semidefinite(matrix, tolerance);
}

bool symmetric_positive_semidefinite(
  const core::StateCovariance & matrix, std::size_t, double tolerance)
{
  return core::is_positive_semidefinite(matrix, tolerance);
}

// 由 2x2 协方差求最大特征值对应的“一维标准差半径”。
// 只用于保守扩张；它不是概率覆盖半径，除非外部联合模型已独立验证。
double largest_sigma(const Covariance2 & covariance)
{
  const double a = covariance[0][0];
  const double b = covariance[0][1];
  const double d = covariance[1][1];
  const double trace = a + d;
  const double discriminant = std::sqrt(std::max(0.0, (a - d) * (a - d) + 4.0 * b * b));
  const double lambda_max = 0.5 * (trace + discriminant);
  return std::sqrt(std::max(0.0, lambda_max));
}

bool crop_inside(const CropRect & crop, const ImageSize & size)
{
  return crop.width > 0 && crop.height > 0 && crop.x >= 0 && crop.y >= 0 &&
         crop.x + crop.width <= size.width && crop.y + crop.height <= size.height;
}

// 把本帧姿态误差写进 FrameContext 的只读副本。旋转采用 imuabs 左乘；
// 平移通过把世界点移动 -delta 来表达相机原点的移动。
FrameContext perturbed_frame(
  const FrameContext & frame, const std::array<double, 3> & rotation_delta,
  const std::array<double, 3> & translation_delta)
{
  FrameContext perturbed = frame;

  (void)translation_delta;

  const std::array<double, 4> & q = frame.pose.q_imubody_to_imuabs_wxyz;
  Eigen::Quaterniond original(q[0], q[1], q[2], q[3]);
  original.normalize();

  const double angle = std::sqrt(
    rotation_delta[0] * rotation_delta[0] + rotation_delta[1] * rotation_delta[1] +
    rotation_delta[2] * rotation_delta[2]);
  if (angle > 0) {
    const Eigen::Vector3d axis(
      rotation_delta[0] / angle, rotation_delta[1] / angle, rotation_delta[2] / angle);
    const Eigen::Quaterniond delta(Eigen::AngleAxisd(angle, axis));
    const Eigen::Quaterniond rotated = delta * original;
    perturbed.pose.q_imubody_to_imuabs_wxyz = {
      rotated.w(), rotated.x(), rotated.y(), rotated.z()};
  }

  perturbed.pose.image_reference_time = frame.timing.image_time;
  return perturbed;
}

// 世界点平移：相机原点在世界上移动 +delta，等价于世界点移动 -delta。
ArmorPose shifted_armor(const ArmorPose & armor, const std::array<double, 3> & translation_delta)
{
  ArmorPose shifted = armor;
  for (std::size_t i = 0; i < 3; ++i) shifted.center_world_m[i] -= translation_delta[i];
  return shifted;
}

struct SupportProjection
{
  std::vector<PixelPoint> points;
  std::vector<double> depths;
  bool valid = false;
};

// 用本帧姿态、给定状态和时刻投影所有候选的固定支撑点。
// 只通过 Solver 的公开 checked 接口，不读取或写回 Solver 的全局姿态。
SupportProjection project_supports(
  const core::EstimateSnapshot & estimate, const Solver & solver, const FrameContext & frame,
  double min_depth_m)
{
  SupportProjection result;
  const auto armors = core::enumerate_model_armors(estimate);
  if (armors.empty()) return result;

  for (const auto & armor : armors) {
    const auto projected = solver.reproject_armor_checked(
      armor, estimate.model.geometry, frame, min_depth_m);
    if (!projected.has_value()) return result;
    if (projected->support_points.size() != estimate.model.geometry.roi_support_points_m.size()) {
      return result;
    }
    for (const auto & point : projected->support_points) {
      result.points.push_back(point);
      if (!finite_point(point)) return result;
    }
    result.depths.insert(
      result.depths.end(), projected->camera_depth_m.begin(), projected->camera_depth_m.end());
  }
  result.valid = !result.points.empty();
  return result;
}

// 数值雅可比：对状态 11 维、姿态 6 维、图像时刻 1 维分别扰动。
// 每一列都从同一基准状态出发，不叠加扰动；任何一列失败则返回 false，
// 调用方会保留保守 margin 而不伪造一个 0 协方差。
bool numeric_jacobian(
  const core::EstimateSnapshot & estimate_at_frame, const Solver & solver,
  const FrameContext & frame, const ProjectionErrorBudget & errors, double min_depth_m,
  std::vector<std::array<double, 2 * 11>> * state_jacobian,
  std::vector<std::array<double, 2 * 6>> * pose_jacobian, double * time_derivative_norm,
  double * time_step_s)
{
  if (!state_jacobian || !pose_jacobian || !time_derivative_norm || !time_step_s) return false;

  const SupportProjection base = project_supports(estimate_at_frame, solver, frame, min_depth_m);
  if (!base.valid) return false;

  const std::size_t point_count = base.points.size();
  state_jacobian->assign(point_count, {});
  pose_jacobian->assign(point_count, {});
  *time_derivative_norm = 0.0;

  const core::StateVector & values = estimate_at_frame.mean.values;

  // ---- 状态 11 维 ----
  for (std::size_t component = 0; component < core::state_dimension; ++component) {
    const double scale = std::max(1.0, std::abs(values[component]));
    const double step = 1e-5 * scale;
    core::EstimateSnapshot plus = estimate_at_frame;
    core::EstimateSnapshot minus = estimate_at_frame;
    plus.mean.values[component] += step;
    minus.mean.values[component] -= step;

    const SupportProjection p = project_supports(plus, solver, frame, min_depth_m);
    const SupportProjection m = project_supports(minus, solver, frame, min_depth_m);
    if (!p.valid || !m.valid || p.points.size() != point_count || m.points.size() != point_count) {
      return false;
    }
    for (std::size_t i = 0; i < point_count; ++i) {
      (*state_jacobian)[i][component * 2 + 0] =
        (p.points[i].x - m.points[i].x) / (2.0 * step);
      (*state_jacobian)[i][component * 2 + 1] =
        (p.points[i].y - m.points[i].y) / (2.0 * step);
    }
  }

  // ---- 姿态 6 维：旋转 3 + 世界平移 3 ----
  for (std::size_t axis = 0; axis < 6; ++axis) {
    const double step = axis < 3 ? 1e-5 : 1e-4;
    std::array<double, 3> rotation_plus{}, rotation_minus{}, translation_plus{},
      translation_minus{};

    if (axis < 3) {
      rotation_plus[axis] = step;
      rotation_minus[axis] = -step;
    } else {
      translation_plus[axis - 3] = step;
      translation_minus[axis - 3] = -step;
    }

    FrameContext frame_plus = perturbed_frame(frame, rotation_plus, translation_plus);
    FrameContext frame_minus = perturbed_frame(frame, rotation_minus, translation_minus);

    // 平移扰动通过移动所有世界点表达；旋转扰动通过帧四元数表达。
    const auto armors = core::enumerate_model_armors(estimate_at_frame);
    std::vector<PixelPoint> plus_points, minus_points;
    bool ok = true;
    for (const auto & armor : armors) {
      const auto plus_armor = shifted_armor(armor, translation_plus);
      const auto minus_armor = shifted_armor(armor, translation_minus);
      const auto p = solver.reproject_armor_checked(
        plus_armor, estimate_at_frame.model.geometry, frame_plus, min_depth_m);
      const auto m = solver.reproject_armor_checked(
        minus_armor, estimate_at_frame.model.geometry, frame_minus, min_depth_m);
      if (!p.has_value() || !m.has_value() || p->support_points.size() != m->support_points.size()) {
        ok = false;
        break;
      }
      plus_points.insert(plus_points.end(), p->support_points.begin(), p->support_points.end());
      minus_points.insert(minus_points.end(), m->support_points.begin(), m->support_points.end());
    }
    if (!ok || plus_points.size() != point_count || minus_points.size() != point_count) return false;

    for (std::size_t i = 0; i < point_count; ++i) {
      (*pose_jacobian)[i][axis * 2 + 0] =
        (plus_points[i].x - minus_points[i].x) / (2.0 * step);
      (*pose_jacobian)[i][axis * 2 + 1] =
        (plus_points[i].y - minus_points[i].y) / (2.0 * step);
    }
  }

  // ---- 时间 1 维 ----
  // 只要**有**时间界或时间方差就求 d(pixel)/dt：保守包络也必须能利用
  // 已给出的时间界，不能因为"没有方差"就把运动目标的时间误差丢成 0。
  if (errors.bounded_time_error.has_value() || errors.image_time_variance_s2.has_value()) {
    double step = 1e-3;
    if (errors.bounded_time_error.has_value() &&
        errors.bounded_time_error->count() > 0) {
      step = std::max(std::min(errors.bounded_time_error->count(), 0.05), 1e-4);
    } else if (errors.image_time_variance_s2.has_value() &&
               *errors.image_time_variance_s2 > 0) {
      step = std::max(
        std::min(std::sqrt(*errors.image_time_variance_s2), 0.05), 1e-4);
    }

    const auto destination = core::TimePoint(
      frame.timing.image_time +
      std::chrono::duration_cast<core::Clock::duration>(Seconds(step)));
    const auto propagated = core::propagate_estimate(estimate_at_frame, destination);
    if (!propagated.estimate.has_value()) return false;
    const SupportProjection p =
      project_supports(*propagated.estimate, solver, frame, min_depth_m);
    if (!p.valid || p.points.size() != point_count) return false;

    *time_step_s = step;
    for (std::size_t i = 0; i < point_count; ++i) {
      const double dx = (p.points[i].x - base.points[i].x) / step;
      const double dy = (p.points[i].y - base.points[i].y) / step;
      *time_derivative_norm = std::max(*time_derivative_norm, std::sqrt(dx * dx + dy * dy));
    }
  }

  return true;
}

// 由 6x6 姿态协方差和姿态雅可比求 2x2 像素协方差。
Covariance2 pose_covariance_for(
  const std::array<double, 2 * 6> & jacobian,
  const std::array<std::array<double, 6>, 6> & covariance)
{
  Covariance2 out{};
  for (std::size_t row = 0; row < 2; ++row) {
    for (std::size_t col = 0; col < 2; ++col) {
      double sum = 0.0;
      for (std::size_t i = 0; i < 6; ++i) {
        for (std::size_t j = 0; j < 6; ++j) {
          sum += jacobian[i * 2 + row] * covariance[i][j] * jacobian[j * 2 + col];
        }
      }
      out[row][col] = sum;
    }
  }
  return out;
}

Covariance2 add_covariance(const Covariance2 & a, const Covariance2 & b)
{
  Covariance2 out{};
  for (std::size_t i = 0; i < 2; ++i)
    for (std::size_t j = 0; j < 2; ++j) out[i][j] = a[i][j] + b[i][j];
  return out;
}

Covariance2 state_covariance_for(
  const std::array<double, 2 * 11> & jacobian, const core::StateCovariance & covariance)
{
  Covariance2 out{};
  for (std::size_t row = 0; row < 2; ++row) {
    for (std::size_t col = 0; col < 2; ++col) {
      double sum = 0.0;
      for (std::size_t i = 0; i < core::state_dimension; ++i) {
        for (std::size_t j = 0; j < core::state_dimension; ++j) {
          sum += jacobian[i * 2 + row] * covariance[i][j] * jacobian[j * 2 + col];
        }
      }
      out[row][col] = sum;
    }
  }
  return out;
}

}  // namespace

std::vector<ConfigIssue> validate_uncertainty_config(const UncertaintyConfig & config)
{
  std::vector<ConfigIssue> issues;

  if (!config.enabled) return issues;

  if (!config.minimum_model_margin_px.has_value()) {
    issues.push_back(
      {"predictive_roi.uncertainty.minimum_model_margin_px",
       "enabled uncertainty requires an explicit model-bias pixel floor; it is never inferred"});
  } else if (
    !finite(*config.minimum_model_margin_px) || *config.minimum_model_margin_px < 0) {
    issues.push_back(
      {"predictive_roi.uncertainty.minimum_model_margin_px",
       "model-bias pixel floor must be finite and non-negative"});
  }

  if (config.sigma_multiplier.has_value()) {
    if (!finite(*config.sigma_multiplier) || *config.sigma_multiplier <= 0) {
      issues.push_back(
        {"predictive_roi.uncertainty.sigma_multiplier",
         "sigma multiplier must be finite and positive"});
    }
    // 保守包络不使用 sigma（没有概率含义），但允许它存在：
    // M06 的 pipeline 在校验启用配置时会要求该字段，二者必须兼容，
    // 否则保守模式在真实链路上永远无法启用。值本身在保守模式下被忽略。
  }

  if (config.switch_margin_px.has_value()) {
    if (!finite(*config.switch_margin_px) || *config.switch_margin_px < 0) {
      issues.push_back(
        {"predictive_roi.uncertainty.switch_margin_px",
         "switch/miss margin must be finite and non-negative"});
    }
  }

  if (config.recovery_hold.has_value()) {
    if (!finite(config.recovery_hold->count()) || config.recovery_hold->count() <= 0) {
      issues.push_back(
        {"predictive_roi.uncertainty.recovery_hold",
         "recovery hold must be finite and positive when present"});
    }
  }

  if (config.model == BoundaryModel::calibrated_linearized && !config.sigma_multiplier.has_value()) {
    issues.push_back(
      {"predictive_roi.uncertainty.sigma_multiplier",
       "calibrated_linearized requires an explicit sigma multiplier"});
  }

  return issues;
}

BoundaryAssessment assess_projection_uncertainty(
  const core::EstimateSnapshot & estimate, const Solver & solver, const FrameContext & frame,
  const ProjectionResult & projection, const ProjectionErrorBudget & errors,
  const UncertaintyConfig & config)
{
  BoundaryAssessment assessment;
  assessment.key = frame.key;
  assessment.error_model_key = errors.evidence_key;

  if (!config.enabled) {
    assessment.reason = Reason::roi_disabled;
    return assessment;
  }

  const auto config_issues = validate_uncertainty_config(config);
  if (!config_issues.empty()) {
    assessment.reason = Reason::invalid_configuration;
    return assessment;
  }

  // 1. 输入帧/投影身份必须一致；不把旧投影贴到新帧上。
  if (
    projection.key.stream_epoch != frame.key.stream_epoch ||
    projection.key.frame_id != frame.key.frame_id) {
    assessment.reason = Reason::frame_mismatch;
    return assessment;
  }
  if (projection.reason != Reason::none || projection.candidates.empty()) {
    assessment.reason = projection.reason != Reason::none ? projection.reason
                                                          : Reason::no_projectable_candidates;
    return assessment;
  }

  // 2. 姿态不可用时不传播；不是“姿态误差为 0”。
  if (frame.pose.quality == core::PoseQuality::unavailable) {
    assessment.reason = Reason::pose_unavailable;
    return assessment;
  }

  // 3. 误差预算本身必须有合法值；如果提供了却非法，直接拒绝，不做静默裁剪。
  if (errors.camera_pose_covariance.has_value()) {
    if (!symmetric_positive_semidefinite(
          *errors.camera_pose_covariance, 6, kFiniteTolerance)) {
      assessment.reason = Reason::invalid_configuration;
      return assessment;
    }
    if (!errors.joint_error_model_validated) {
      // 未验证的 6 维顺序/相关性不能用于概率/协方差传播。
      assessment.error_model_key = errors.evidence_key + ":pose6_unvalidated";
    }
  }
  if (errors.image_time_variance_s2.has_value()) {
    if (!finite(*errors.image_time_variance_s2) || *errors.image_time_variance_s2 < 0) {
      assessment.reason = Reason::invalid_configuration;
      return assessment;
    }
  }
  for (const auto * value :
       {&errors.bounded_pose_angle_rad, &errors.bounded_translation_m}) {
    if (value->has_value() && (!finite(**value) || **value < 0)) {
      assessment.reason = Reason::invalid_configuration;
      return assessment;
    }
  }
  if (errors.bounded_time_error.has_value() &&
      (!finite(errors.bounded_time_error->count()) || errors.bounded_time_error->count() < 0)) {
    assessment.reason = Reason::invalid_configuration;
    return assessment;
  }

  if (core::validate_estimate(estimate) != core::EstimateFailure::none) {
    assessment.reason = Reason::invalid_target;
    return assessment;
  }
  if (
    estimate.state_time > frame.timing.image_time ||
    estimate.state_time == core::TimePoint{}) {
    assessment.reason = Reason::negative_prediction_dt;
    return assessment;
  }

  // 状态 P 本身必须是有限、对称、半正定；不能靠传播把坏矩阵洗白。
  if (!symmetric_positive_semidefinite(estimate.covariance, core::state_dimension,
                                       kFiniteTolerance)) {
    assessment.reason = Reason::invalid_target;
    return assessment;
  }

  // 4. 预测到本帧图像时刻，再取支撑点。此副本不写回正式状态。
  const auto predicted = core::propagate_estimate(estimate, frame.timing.image_time);
  if (!predicted.estimate.has_value() || predicted.reason != core::EstimateFailure::none) {
    assessment.reason = Reason::invalid_target;
    return assessment;
  }
  const core::EstimateSnapshot & at_frame = *predicted.estimate;

  // 5. 本帧投影用的最小深度必须来自真实几何；这里不引入新的安全常数。
  const double min_depth_m = 1e-6;

  // 6. 每个支撑点分别计算。先校验基数，确保与投影索引一一对应。
  std::vector<std::array<double, 2 * 11>> state_jacobian;
  std::vector<std::array<double, 2 * 6>> pose_jacobian;
  double time_derivative_norm = 0.0;
  double time_step_s = 0.0;

  const bool jacobian_ok = numeric_jacobian(
    at_frame, solver, frame, errors, min_depth_m, &state_jacobian, &pose_jacobian,
    &time_derivative_norm, &time_step_s);

  // A missing derivative cannot justify a floor-only envelope for known P/time
  // errors. Reject the assessment so the caller searches the complete frame.
  if (!jacobian_ok) {
    assessment.reason = Reason::invalid_projection;
    return assessment;
  }

  // 概率/协方差口径要求“两项协方差都在”且联合模型已独立验证。
  // 只有速度/角度包络或只有时间界，仍只能给保守 margin，不能宣称覆盖率。
  const bool pose_covariance_present = errors.camera_pose_covariance.has_value();
  const bool time_covariance_present = errors.image_time_variance_s2.has_value();
  const bool full_error_model =
    jacobian_ok && pose_covariance_present && time_covariance_present &&
    errors.joint_error_model_validated && (config.model == BoundaryModel::calibrated_linearized);

  // 缺少的证据不当作 0：只保留保守 margin，不输出一个假装完整的协方差。
  double bounded_pose_margin = 0.0;
  const double image_diagonal = diagonal_of(frame.original_size);
  if (errors.bounded_pose_angle_rad.has_value()) {
    bounded_pose_margin += *errors.bounded_pose_angle_rad * image_diagonal;
  }
  if (errors.bounded_translation_m.has_value()) {
    // 用“图像对角线/最近深度”作为线性保守包络；不是概率覆盖率。
    double nearest_depth = std::numeric_limits<double>::max();
    for (const auto & candidate : projection.candidates) {
      for (double depth : candidate.camera_depth_m) {
        if (finite(depth) && depth > 0) nearest_depth = std::min(nearest_depth, depth);
      }
    }
    if (finite(nearest_depth) && nearest_depth < std::numeric_limits<double>::max()) {
      bounded_pose_margin += *errors.bounded_translation_m / nearest_depth * image_diagonal;
    } else {
      bounded_pose_margin = std::numeric_limits<double>::infinity();
    }
  }
  if (errors.bounded_time_error.has_value() && jacobian_ok) {
    bounded_pose_margin +=
      std::abs(errors.bounded_time_error->count()) * time_derivative_norm;
  }

  if (!finite(bounded_pose_margin)) {
    assessment.reason = Reason::invalid_projection;
    return assessment;
  }

  const double sigma_multiplier = config.sigma_multiplier.value_or(1.0);

  // 7. 组装每个候选/支撑点的结果。
  std::size_t flat_index = 0;
  for (const auto & candidate : projection.candidates) {
    for (std::size_t support_index = 0; support_index < candidate.support_points.size();
         ++support_index) {
      PixelSupportUncertainty uncertainty;
      uncertainty.model_index = candidate.model_index;
      uncertainty.support_index = support_index;

      // 保守包络仍然要传播**已经知道**的状态不确定性：
      // 小 P 只是增量小，不能因此把已知不确定性当成 0。模型偏差下限
      // 与状态/姿态/时间项相加，所以下限永远不能被 P 压掉。
      double known_state_margin = 0.0;
      if (jacobian_ok && flat_index < state_jacobian.size()) {
        const Covariance2 state_covariance = state_covariance_for(
          state_jacobian[flat_index], at_frame.covariance);
        const bool state_finite =
          finite(state_covariance[0][0]) && finite(state_covariance[0][1]) &&
          finite(state_covariance[1][0]) && finite(state_covariance[1][1]);
        if (!state_finite || !core::is_positive_semidefinite(state_covariance)) {
          assessment.reason = Reason::invalid_target;
          return assessment;
        }
        known_state_margin = largest_sigma(state_covariance);
      }
      uncertainty.conservative_margin_px =
        *config.minimum_model_margin_px + bounded_pose_margin + known_state_margin;

      if (full_error_model && flat_index < state_jacobian.size()) {
        Covariance2 covariance = state_covariance_for(
          state_jacobian[flat_index], at_frame.covariance);
        if (errors.camera_pose_covariance.has_value()) {
          covariance = add_covariance(
            covariance, pose_covariance_for(
              pose_jacobian[flat_index], *errors.camera_pose_covariance));
        }
        if (errors.image_time_variance_s2.has_value()) {
          // 时间雅可比只用其范数；方向按保守等向扩张，避免需要额外存储
          // 一个未在接口中声明的 2x1 时间列。
          covariance[0][0] +=
            *errors.image_time_variance_s2 * time_derivative_norm * time_derivative_norm;
          covariance[1][1] +=
            *errors.image_time_variance_s2 * time_derivative_norm * time_derivative_norm;
        }

        // 2x2 也用特征值判定：只查对角与行列式会把数值上不定的结果放过。
        const bool covariance_ok = core::is_positive_semidefinite(covariance, 1e-9);
        if (!covariance_ok) {
          // 传播结果非法：明确拒绝并回退到全图；不得继续宣称覆盖受支持。
          assessment.reason = Reason::invalid_projection;
          return assessment;
        }
        uncertainty.covariance_px2 = covariance;
        uncertainty.conservative_margin_px += sigma_multiplier * largest_sigma(covariance);
      }

      assessment.supports.push_back(uncertainty);
      ++flat_index;
    }
  }

  if (assessment.supports.empty()) {
    assessment.reason = Reason::invalid_projection;
    return assessment;
  }

  // 8. 只有“已独立验证的联合模型 + 完整误差证据 + 校准模式”才允许概率口径。
  assessment.probability_coverage_supported = full_error_model;
  if (!full_error_model) {
    assessment.error_model_key += ":conservative_envelope_no_probability";
  } else {
    assessment.error_model_key += std::string(":") + kPoseCovarianceOrder;
  }

  assessment.reason = Reason::none;
  return assessment;
}

RoiBoundsResult expand_uncertain_bounds(
  const RoiBoundsResult & base, const ProjectionResult & projection,
  const BoundaryAssessment & uncertainty, const FrameContext & frame,
  bool armor_switch_or_model_mismatch, const RoiConfig & roi, const UncertaintyConfig & config)
{
  // 消融入口：关闭时结果必须与固定 ROI 完全一致，不做任何多余扩张。
  if (!config.enabled) return base;

  if (
    base.key.stream_epoch != frame.key.stream_epoch ||
    base.key.frame_id != frame.key.frame_id) {
    RoiBoundsResult failed;
    failed.key = frame.key;
    failed.reason = Reason::frame_mismatch;
    return failed;
  }

  // 基础 ROI 本身失败：不确定性不能把非法框“修好”。
  if (!base.crop.has_value()) return base;

  if (!validate_uncertainty_config(config).empty()) {
    RoiBoundsResult failed;
    failed.key = frame.key;
    failed.reason = Reason::invalid_configuration;
    return failed;
  }

  if (
    uncertainty.reason != Reason::none || uncertainty.supports.empty() ||
    uncertainty.key.stream_epoch != frame.key.stream_epoch ||
    uncertainty.key.frame_id != frame.key.frame_id) {
    RoiBoundsResult failed;
    failed.key = frame.key;
    failed.reason =
      uncertainty.reason != Reason::none ? uncertainty.reason : Reason::frame_mismatch;
    return failed;
  }

  if (
    projection.key.stream_epoch != frame.key.stream_epoch ||
    projection.key.frame_id != frame.key.frame_id) {
    RoiBoundsResult failed;
    failed.key = frame.key;
    failed.reason = Reason::frame_mismatch;
    return failed;
  }

  if (!crop_inside(*base.crop, frame.original_size)) {
    RoiBoundsResult failed;
    failed.key = frame.key;
    failed.reason = Reason::invalid_roi;
    return failed;
  }

  double extra_margin = *config.minimum_model_margin_px;
  for (const auto & support : uncertainty.supports) {
    extra_margin = std::max(extra_margin, support.conservative_margin_px);
  }

  // 装甲切换/模型不一致是独立于状态 P 的外观风险：小 P 不能把它压到 0。
  if (armor_switch_or_model_mismatch) {
    if (!config.switch_margin_px.has_value()) {
      RoiBoundsResult failed;
      failed.key = frame.key;
      failed.reason = Reason::invalid_configuration;
      return failed;
    }
    extra_margin += *config.switch_margin_px;
  }

  if (!finite(extra_margin) || extra_margin < 0) {
    RoiBoundsResult failed;
    failed.key = frame.key;
    failed.reason = Reason::invalid_projection;
    return failed;
  }


  const int margin = static_cast<int>(std::ceil(extra_margin));
  const int image_width = frame.original_size.width;
  const int image_height = frame.original_size.height;
  if (image_width <= 0 || image_height <= 0) {
    RoiBoundsResult failed;
    failed.key = frame.key;
    failed.reason = Reason::empty_image;
    return failed;
  }

  int x0 = base.crop->x - margin;
  int y0 = base.crop->y - margin;
  int x1 = base.crop->x + base.crop->width + margin;
  int y1 = base.crop->y + base.crop->height + margin;

  if (x1 <= 0 || y1 <= 0 || x0 >= image_width || y0 >= image_height) {
    RoiBoundsResult failed;
    failed.key = frame.key;
    failed.reason = Reason::invalid_roi;
    return failed;
  }

  x0 = std::max(x0, 0);
  y0 = std::max(y0, 0);
  x1 = std::min(x1, image_width);
  y1 = std::min(y1, image_height);

  const int width = x1 - x0;
  const int height = y1 - y0;
  if (width <= 0 || height <= 0) {
    RoiBoundsResult failed;
    failed.key = frame.key;
    failed.reason = Reason::invalid_roi;
    return failed;
  }

  // Apply the same minimum-size/edge policy as fixed ROI, even for zero
  // additional margin. A minimum larger than the image falls back to full.
  const auto fitted = fit_minimum_crop(
    {x0, y0, width, height}, frame.original_size,
    roi.min_crop_size.value_or(ImageSize{1,1}));
  if (!fitted) {
    RoiBoundsResult failed;
    failed.key = frame.key;
    failed.reason = Reason::invalid_roi;
    return failed;
  }
  const int final_x = fitted->x, final_y = fitted->y;
  const int final_width = fitted->width, final_height = fitted->height;

  if (roi.max_crop_area_ratio.has_value()) {
    const double area_ratio =
      static_cast<double>(final_width) * final_height /
      (static_cast<double>(image_width) * image_height);
    if (area_ratio > *roi.max_crop_area_ratio) {
      // 扩张到几乎全图：直接回全图，不再退化成一个“看起来像 ROI”的坏框。
      RoiBoundsResult failed;
      failed.key = frame.key;
      failed.reason = Reason::excessive_roi_area;
      return failed;
    }
  }

  RoiBoundsResult expanded;
  expanded.key = frame.key;
  expanded.crop = CropRect{final_x, final_y, final_width, final_height};
  expanded.reason = Reason::none;
  return expanded;
}

}  // namespace auto_aim::roi
