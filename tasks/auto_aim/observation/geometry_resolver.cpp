#include "association.hpp"

#include <algorithm>
#include <cmath>

#include "tasks/auto_aim/armor.hpp"
#include "tasks/auto_aim/core/geometry.hpp"

namespace auto_aim::observation
{
namespace
{
// 把类别证据还原为 (name, type)。返回 false 表示无法确定类别。
//
// v5 与 v11 的类别语义不同，必须各自还原：
//   v5 ：color_id 与 number_id 是独立输出；
//   v11：单一 class_id 经 armor_properties 映射到 (color, name, type)。
bool resolve_class(
  const ImageDetection & observation, std::string & name, std::string & type)
{
  // v11：单一类别 ID。
  if (observation.classes.class_id >= 0) {
    const auto id = static_cast<std::size_t>(observation.classes.class_id);
    if (id >= auto_aim::armor_properties.size()) return false;
    const auto & property = auto_aim::armor_properties[id];
    name = auto_aim::ARMOR_NAMES[std::get<1>(property)];
    type = auto_aim::ARMOR_TYPES[std::get<2>(property)];
    return true;
  }

  // v5：号码 → 名称/类型，与 Armor 的 v5 构造器保持同一映射。
  if (observation.classes.number_id >= 0) {
    const int num_id = observation.classes.number_id;
    if (num_id > static_cast<int>(auto_aim::ARMOR_NAMES.size()) - 1) return false;
    const auto armor_name = num_id == 0  ? auto_aim::ArmorName::sentry
                            : num_id > 5 ? auto_aim::ArmorName(num_id)
                                         : auto_aim::ArmorName(num_id - 1);
    name = auto_aim::ARMOR_NAMES[armor_name];
    type = auto_aim::ARMOR_TYPES[num_id == 1 ? auto_aim::ArmorType::big
                                             : auto_aim::ArmorType::small];
    return true;
  }

  return false;
}

// 类别证据是否与几何资产声明的类别映射一致。
// 不匹配意味着这条检测的物理身份与几何假设冲突——不能拿它做 PnP。
// 这里必须**真正比较**类别，只检查字段非空会把"one"解成"three"的几何。
bool class_matches(const ImageDetection & observation, const core::ArmorGeometry & geometry)
{
  if (geometry.class_mapping_key != "armor_properties_v1" ||
      observation.classes.mapping_key != geometry.class_mapping_key) return false;
  if (geometry.armor_name.empty() || geometry.armor_type.empty()) return false;

  std::string name, type;
  if (!resolve_class(observation, name, type)) return false;

  return name == geometry.armor_name && type == geometry.armor_type;
}

core::GeometryIssue to_issue(Rejection reason)
{
  switch (reason) {
    case Rejection::geometry_unconfirmed:
      return core::GeometryIssue::unconfirmed;
    case Rejection::geometry_definition_mismatch:
      return core::GeometryIssue::definition_mismatch;
    default:
      return core::GeometryIssue::none;
  }
}

}  // namespace

GeometryResolution resolve_geometry(
  const ImageDetection & observation, const core::ObservationDefinition & definition,
  const core::GeometryContext & geometry)
{
  GeometryResolution resolution;
  resolution.observation_id = observation.id;
  resolution.reason = Rejection::geometry_unconfirmed;

  // ---- 1. 观测定义必须非空且与资产声明的兼容定义一致 ----
  // 权重与关键点语义共同确定"这四个点是什么"，缺一不可。
  if (
    definition.weights_key.empty() || definition.keypoint_definition_key.empty()) {
    resolution.reason = Rejection::geometry_definition_mismatch;
    return resolution;
  }

  // 空目录：允许检测，但没有任何几何资格。这是合法的"只检测"模式，
  // 不是错误——上报 unconfirmed 而不是抛异常。
  if (geometry.catalog.definitions.empty()) {
    resolution.reason = Rejection::geometry_unconfirmed;
    return resolution;
  }

  // ---- 2. 找到与观测定义兼容的几何资产 ----
  const core::ArmorGeometry * matched = nullptr;
  for (const auto & candidate : geometry.catalog.definitions) {
    if (
      candidate.compatible_observation.weights_key != definition.weights_key ||
      candidate.compatible_observation.keypoint_definition_key !=
        definition.keypoint_definition_key) {
      continue;
    }
    if (!class_matches(observation, candidate)) continue;

    matched = &candidate;
    break;
  }

  if (matched == nullptr) {
    // 找不到兼容资产：可能权重不同、点义不同，或类别映射不覆盖此类别。
    resolution.reason = Rejection::geometry_definition_mismatch;
    resolution.readiness.pnp_issue = core::GeometryIssue::definition_mismatch;
    resolution.readiness.projection_issue = core::GeometryIssue::definition_mismatch;
    return resolution;
  }

  // ---- 3. 评估该资产的资格 ----
  const auto readiness = core::evaluate_geometry_readiness(*matched, geometry);
  resolution.readiness = readiness;
  resolution.geometry = *matched;

  if (readiness.allow_pnp) {
    resolution.reason = Rejection::none;
    return resolution;
  }

  // 不授予 PnP 时，按具体原因映射到拒绝码，便于上层区分。
  switch (readiness.pnp_issue) {
    case core::GeometryIssue::unconfirmed:
      resolution.reason = Rejection::geometry_unconfirmed;
      break;
    case core::GeometryIssue::definition_mismatch:
      resolution.reason = Rejection::geometry_definition_mismatch;
      break;
    case core::GeometryIssue::unknown_correspondence:
      resolution.reason = Rejection::unknown_point_correspondence;
      break;
    case core::GeometryIssue::legacy_scope_mismatch:
      // 旧参考几何越界使用：这是定义层面的拒绝。
      resolution.reason = Rejection::geometry_definition_mismatch;
      break;
    case core::GeometryIssue::missing_roi_support:
      // 缺支撑区域只剥夺投影资格，PnP 仍应可用。
      // 理论上不会走到这里（allow_pnp 已为真），保留以防将来改动。
      resolution.reason = Rejection::none;
      break;
    case core::GeometryIssue::invalid_physical_points:
      resolution.reason = Rejection::invalid_geometry;
      break;
    case core::GeometryIssue::unconfirmed_mount:
      resolution.reason = Rejection::geometry_unconfirmed;
      break;
    case core::GeometryIssue::model_mismatch:
      resolution.reason = Rejection::geometry_definition_mismatch;
      break;
    case core::GeometryIssue::none:
      resolution.reason = Rejection::none;
      break;
  }

  (void)to_issue;
  return resolution;
}

}  // namespace auto_aim::observation
