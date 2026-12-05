#include "initialization.hpp"
#include "tasks/auto_aim/core/psd.hpp"

#include <cmath>
#include <set>

#include "tasks/auto_aim/armor.hpp"
#include "tools/math_tools.hpp"

namespace auto_aim::observation
{
namespace
{

bool finite(double v) { return std::isfinite(v); }

// 模型规则必须能唯一确定装甲数与半径约束。
bool rule_is_usable(const InitialModelRule & rule)
{
  if (rule.model.armor_count != 2 && rule.model.armor_count != 3 && rule.model.armor_count != 4) {
    return false;
  }
  if (rule.model.rules.kind == core::ModelKind::unknown) return false;
  // 半径必须有依据：要么来自规则，要么必须能从观测几何推出。
  if (rule.initial_radius_m.has_value()) {
    if (!finite(*rule.initial_radius_m) || !(*rule.initial_radius_m > 0)) return false;
  }
  return true;
}

}  // namespace

InitializationResult make_initial_estimate(
  const PoseHypothesis & observation, const GeometryResolution & geometry,
  const InitialModelRule & model, const core::FrameContext & frame,
  const core::FrameCommitContext & transaction, std::uint64_t next_generation)
{
  InitializationResult result;
  result.reason = Rejection::invalid_geometry;

  // ---- 1. 观测必须是合法真实 PnP ----
  if (observation.observation_id == 0) return result;
  for (std::size_t i = 0; i < 4; ++i) {
    if (!finite(observation.measurement[i])) return result;
  }
  if (!(observation.measurement[2] > 0)) return result;      // 距离必须为正
  if (!(observation.minimum_corner_depth_m > 0)) return result;

  // ---- 2. 几何必须已确认且允许 PnP ----
  if (!geometry.geometry.has_value() || !geometry.readiness.allow_pnp) {
    result.reason = Rejection::geometry_unconfirmed;
    return result;
  }

  // ---- 3. 模型规则必须有依据 ----
  if (!rule_is_usable(model)) {
    result.reason = Rejection::geometry_definition_mismatch;
    return result;
  }
  if (model.model.geometry.definition_key != geometry.geometry->definition_key) {
    // 规则绑定的几何与解析出的几何不是同一份资产。
    result.reason = Rejection::geometry_definition_mismatch;
    return result;
  }

  // ---- 4. 事务上下文必须就是本帧 ----
  if (
    transaction.key.stream_epoch != frame.key.stream_epoch ||
    transaction.key.frame_id != frame.key.frame_id) {
    result.reason = Rejection::frame_mismatch;
    return result;
  }
  if (transaction.kind != core::CommitKind::initialization) {
    result.reason = Rejection::update_failed;
    return result;
  }

  // ---- 5. 从真实几何与观测构造 11 维初值 ----
  core::EstimateSnapshot estimate;

  const double yaw = observation.measurement[0];
  const double pitch = observation.measurement[1];
  const double distance = observation.measurement[2];
  const double armor_yaw = observation.measurement[3];

  // measurement[0..2] 是 Solver 已算好的**世界系** ypd（见 solver.cpp 的
  // hypothesis.measurement = xyz2ypd(xyz_in_world)），因此中心位置可直接由
  // 球坐标反解，不需要再引一套外参变换。
  const double center_yaw = yaw;
  const double center_pitch = pitch;

  // 装甲中心相对车辆中心的偏移：沿装甲法线方向后退一个半径。
  // 半径必须来自规则；没有就用观测距离的比例估计——那是猜测，所以直接拒绝。
  if (!model.initial_radius_m.has_value()) {
    result.reason = Rejection::invalid_geometry;
    return result;
  }
  const double radius = *model.initial_radius_m;
  if (!(radius > 0)) {
    result.reason = Rejection::invalid_geometry;
    return result;
  }

  // 球坐标反解：与 tools::xyz2ypd 严格互逆。
  const double armor_x = distance * std::cos(center_pitch) * std::cos(center_yaw);
  const double armor_y = distance * std::cos(center_pitch) * std::sin(center_yaw);
  const double armor_z = distance * std::sin(center_pitch);

  // 车辆中心在装甲外侧一个半径处（装甲法线指向车辆中心）。
  const double normal_x = std::cos(armor_yaw);
  const double normal_y = std::sin(armor_yaw);

  core::StateVector values{};
  values[static_cast<std::size_t>(core::StateComponent::center_x)] = armor_x + radius * normal_x;
  values[static_cast<std::size_t>(core::StateComponent::center_y)] = armor_y + radius * normal_y;
  values[static_cast<std::size_t>(core::StateComponent::center_z)] = armor_z;
  // 速度未知：置零，但协方差必须体现"完全未知"，不能给零协方差冒充确定。
  values[static_cast<std::size_t>(core::StateComponent::velocity_x)] = 0;
  values[static_cast<std::size_t>(core::StateComponent::velocity_y)] = 0;
  values[static_cast<std::size_t>(core::StateComponent::velocity_z)] = 0;
  values[static_cast<std::size_t>(core::StateComponent::yaw)] = tools::limit_rad(armor_yaw);
  values[static_cast<std::size_t>(core::StateComponent::yaw_rate)] = 0;
  values[static_cast<std::size_t>(core::StateComponent::radius)] = radius;
  values[static_cast<std::size_t>(core::StateComponent::radius_difference)] = 0;
  values[static_cast<std::size_t>(core::StateComponent::height_difference)] = 0;

  for (std::size_t i = 0; i < core::state_dimension; ++i) {
    if (!finite(values[i])) {
      result.reason = Rejection::non_finite_pose;
      return result;
    }
  }

  estimate.mean.values = values;

  // ---- 6. 协方差：规则必须显式给出，否则不给"看起来很小"的默认值 ----
  if (!model.initial_covariance.has_value()) {
    result.reason = Rejection::invalid_covariance;
    return result;
  }
  estimate.covariance = *model.initial_covariance;
  for (std::size_t i = 0; i < core::state_dimension; ++i) {
    if (!finite(estimate.covariance[i][i]) || estimate.covariance[i][i] <= 0) {
      result.reason = Rejection::invalid_covariance;
      return result;
    }
  }

  // ---- 7. 模型与来源元数据 ----
  // 模型描述（含 geometry_catalog_revision）只能来自规则的来源记录。
  // 不能把 definition_key 或标定键塞进"目录版本"字段冒充版本。
  estimate.model = model.model;
  estimate.source_frame = frame.key;
  estimate.state_time = frame.timing.image_time;
  estimate.last_accepted_observation_time = frame.timing.image_time;
  estimate.target_generation = next_generation;
  estimate.state_revision = 0;  // 初始化本身是第 0 次 revision，提交时递增
  estimate.initialization = core::Initialization::valid;
  estimate.calibration_key = frame.calibration_key;
  estimate.tracker_state = "tracking";

  // ---- 8. 候选事务与消费记录 ----
  InitializationCandidate candidate;
  candidate.transaction = transaction;
  candidate.transaction.kind = core::CommitKind::initialization;
  candidate.estimate = estimate;
  // 初始化消费该观测一次；同帧不得再做测量更新（D-2 / 契约 9）。
  candidate.consumed_observation_ids = {observation.observation_id};

  result.candidate = candidate;
  result.reason = Rejection::none;
  return result;
}

std::vector<std::string> validate_initialization_config(const InitializationConfig & config)
{
  std::vector<std::string> issues;

  if (config.model_rules.empty()) {
    // 空配置合法：表示尚未提供任何已确认模型，只允许检测采样。
    return issues;
  }

  std::set<std::string> keys;
  for (const auto & rule : config.model_rules) {
    if (rule.model.geometry.definition_key.empty()) {
      issues.push_back("model rule has no geometry definition key");
      continue;
    }
    if (!keys.insert(rule.model.geometry.definition_key).second) {
      issues.push_back(
        "duplicate model rule for geometry: " + rule.model.geometry.definition_key);
    }
    if (!rule_is_usable(rule)) {
      issues.push_back(
        "model rule is not usable (armor_count/kind/radius): " + rule.model.geometry.definition_key);
    }
    if (!rule.initial_covariance.has_value()) {
      issues.push_back(
        "model rule has no initial covariance: " + rule.model.geometry.definition_key);
    }
    if (rule.initial_covariance) {
      bool valid = core::is_positive_semidefinite(*rule.initial_covariance);
      for (std::size_t i=0; i<core::state_dimension; ++i)
        valid = valid && finite((*rule.initial_covariance)[i][i]) && (*rule.initial_covariance)[i][i] > 0;
      if (!valid) issues.push_back("model rule initial covariance must be finite PSD with positive diagonal");
    }
    if (rule.evidence_key.empty()) {
      // 没有证据键就无法追溯该规则从何而来。
      issues.push_back("model rule has no evidence key: " + rule.model.geometry.definition_key);
    }
  }

  return issues;
}

}  // namespace auto_aim::observation
