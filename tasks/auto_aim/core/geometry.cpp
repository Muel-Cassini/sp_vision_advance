#include "geometry.hpp"

#include <algorithm>
#include <cmath>
#include <set>
#include <string>

namespace auto_aim::core
{
namespace
{
bool finite(double v) { return std::isfinite(v); }

bool finite_point(const std::array<double, 3> & p)
{
  return finite(p[0]) && finite(p[1]) && finite(p[2]);
}

// 物点必须能唯一确定一个刚体姿态：至少 3 个点，且不能共线。
// 共线点会让 PnP 有无穷多解，返回的"位姿"没有物理意义。
bool non_degenerate(const std::vector<ObjectFeaturePoint> & points)
{
  if (points.size() < 3) return false;

  // 用最大跨度方向估计主轴，再看其余点是否偏离该直线。
  std::array<double, 3> origin = points[0].position_armor_m;
  std::array<double, 3> axis{0, 0, 0};
  double longest = 0;
  for (const auto & p : points) {
    const std::array<double, 3> d{
      p.position_armor_m[0] - origin[0], p.position_armor_m[1] - origin[1],
      p.position_armor_m[2] - origin[2]};
    const double len = std::sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
    if (len > longest) {
      longest = len;
      axis = d;
    }
  }
  if (longest <= 0) return false;

  for (int i = 0; i < 3; ++i) axis[i] /= longest;

  // 计算到主轴的垂直距离；只要有一个点明显偏离，就不是共线。
  double max_perpendicular = 0;
  for (const auto & p : points) {
    const std::array<double, 3> d{
      p.position_armor_m[0] - origin[0], p.position_armor_m[1] - origin[1],
      p.position_armor_m[2] - origin[2]};
    const double along = d[0] * axis[0] + d[1] * axis[1] + d[2] * axis[2];
    const std::array<double, 3> perp{
      d[0] - along * axis[0], d[1] - along * axis[1], d[2] - along * axis[2]};
    max_perpendicular =
      std::max(max_perpendicular, std::sqrt(perp[0] * perp[0] + perp[1] * perp[1] + perp[2] * perp[2]));
  }

  // 1e-6 m = 1 微米；小于此值视为共线。
  return max_perpendicular > 1e-6;
}

bool ids_unique(const std::vector<ObjectFeaturePoint> & points)
{
  std::set<GeometryPointId> seen;
  for (const auto & p : points) {
    if (!seen.insert(p.id).second) return false;
  }
  return true;
}

// 证据是否足以在当前策略/用途下授权 PnP。
GeometryIssue evidence_issue(const ArmorGeometry & geometry, const GeometryContext & context)
{
  switch (geometry.evidence) {
    case GeometryEvidence::confirmed:
      // confirmed 也要绑定实际权重/点义，仅凭枚举值不足以放行。
      if (
        geometry.compatible_observation.weights_key.empty() ||
        geometry.compatible_observation.keypoint_definition_key.empty()) {
        return GeometryIssue::definition_mismatch;
      }
      return GeometryIssue::none;

    case GeometryEvidence::legacy_reference:
      // 旧参考几何只允许用于明确的兼容性实验，不能部署，也不能授权新屏。
      if (context.policy != GeometryPolicy::allow_legacy_reference) {
        return GeometryIssue::legacy_scope_mismatch;
      }
      if (context.use != GeometryUse::legacy_compatibility_experiment) {
        return GeometryIssue::legacy_scope_mismatch;
      }
      if (context.compatibility_dataset_key.empty()) {
        // 没有数据集键就无法限定实验范围，视为越界使用。
        return GeometryIssue::legacy_scope_mismatch;
      }
      if (
        geometry.compatible_observation.weights_key.empty() ||
        geometry.compatible_observation.keypoint_definition_key.empty()) {
        return GeometryIssue::definition_mismatch;
      }
      return GeometryIssue::none;

    case GeometryEvidence::unconfirmed:
    default:
      return GeometryIssue::unconfirmed;
  }
}

}  // namespace

GeometryReadiness evaluate_geometry_readiness(
  const ArmorGeometry & geometry, const GeometryContext & context)
{
  GeometryReadiness readiness;

  // ---- 1. 物点合法性（PnP 前提）----
  GeometryIssue pnp = GeometryIssue::none;

  if (geometry.pnp_object_points.empty()) {
    pnp = GeometryIssue::unknown_correspondence;
  } else if (!ids_unique(geometry.pnp_object_points)) {
    pnp = GeometryIssue::invalid_physical_points;
  } else if (!std::all_of(
               geometry.pnp_object_points.begin(), geometry.pnp_object_points.end(),
               [](const ObjectFeaturePoint & p) { return finite_point(p.position_armor_m); })) {
    pnp = GeometryIssue::invalid_physical_points;
  } else if (!non_degenerate(geometry.pnp_object_points)) {
    pnp = GeometryIssue::invalid_physical_points;
  } else {
    // ---- 2. 证据 / 策略 / 用途 ----
    pnp = evidence_issue(geometry, context);
  }

  // ---- 3. 安装姿态：需要 pitch（或明确的安装模型）----
  if (pnp == GeometryIssue::none) {
    if (!geometry.pitch_rad.has_value() || !finite(*geometry.pitch_rad)) {
      // 倾角未知就无法把装甲坐标系对到刚体坐标系。
      pnp = GeometryIssue::unconfirmed_mount;
    }
  }

  // ---- 4. 目录版本 / 模型版本 ----
  if (pnp == GeometryIssue::none) {
    if (context.catalog.revision.empty()) {
      pnp = GeometryIssue::model_mismatch;
    }
  }

  readiness.allow_pnp = (pnp == GeometryIssue::none);
  readiness.pnp_issue = pnp;

  // ---- 5. 支撑区域：只影响预测投影，不影响 PnP ----
  // 这条是契约 2 的核心：物点/安装完整但缺 ROI 支撑时，仍必须允许 PnP 与全图跟踪。
  GeometryIssue projection = GeometryIssue::none;

  if (!readiness.allow_pnp) {
    projection = pnp;
  } else if (geometry.roi_support_points_m.empty()) {
    projection = GeometryIssue::missing_roi_support;
  } else if (!std::all_of(
               geometry.roi_support_points_m.begin(), geometry.roi_support_points_m.end(),
               [](const std::array<double, 3> & p) { return finite_point(p); })) {
    projection = GeometryIssue::invalid_physical_points;
  }

  readiness.allow_predictive_projection = (projection == GeometryIssue::none);
  readiness.projection_issue = projection;

  return readiness;
}

std::vector<GeometryIssue> validate_geometry_catalog(const GeometryContext & context)
{
  std::vector<GeometryIssue> issues;

  // 空目录是合法的：允许检测采样，只是不提供任何 PnP/ROI 资格。
  // 这里不报错，避免把"新屏尚未建模"变成启动失败。
  if (context.catalog.definitions.empty()) return issues;

  // 有定义时，目录必须声明版本，否则提交无法记录来源版本。
  if (context.catalog.revision.empty()) issues.push_back(GeometryIssue::model_mismatch);

  std::set<std::string> definition_keys;
  std::set<std::pair<std::string, std::string>> name_type_pairs;

  for (const auto & geometry : context.catalog.definitions) {
    // definition_key 必须存在且唯一：它是几何资产的身份。
    if (geometry.definition_key.empty()) {
      issues.push_back(GeometryIssue::definition_mismatch);
    } else if (!definition_keys.insert(geometry.definition_key).second) {
      issues.push_back(GeometryIssue::definition_mismatch);
    }

    // 同一 (name, type) 不应有两条定义，否则关联无法确定用哪条。
    if (!geometry.armor_name.empty() && !geometry.armor_type.empty()) {
      if (!name_type_pairs.insert({geometry.armor_name, geometry.armor_type}).second) {
        issues.push_back(GeometryIssue::definition_mismatch);
      }
    }

    // 物点：ID 唯一、有限、非退化。这里是形状检查，与证据无关。
    if (!geometry.pnp_object_points.empty()) {
      if (!ids_unique(geometry.pnp_object_points)) {
        issues.push_back(GeometryIssue::invalid_physical_points);
      } else if (!std::all_of(
                   geometry.pnp_object_points.begin(), geometry.pnp_object_points.end(),
                   [](const ObjectFeaturePoint & p) {
                     return finite_point(p.position_armor_m);
                   })) {
        issues.push_back(GeometryIssue::invalid_physical_points);
      } else if (!non_degenerate(geometry.pnp_object_points)) {
        issues.push_back(GeometryIssue::invalid_physical_points);
      }
    }

    // 支撑点必须有限；可以为空（表示未建模），那只是缺投影资格。
    if (!std::all_of(
          geometry.roi_support_points_m.begin(), geometry.roi_support_points_m.end(),
          [](const std::array<double, 3> & p) { return finite_point(p); })) {
      issues.push_back(GeometryIssue::invalid_physical_points);
    }

    // 倾角若声明了就必须有限。
    if (geometry.pitch_rad.has_value() && !finite(*geometry.pitch_rad)) {
      issues.push_back(GeometryIssue::unconfirmed_mount);
    }
  }

  // 去重：同一问题重复上报没有额外信息。
  std::sort(issues.begin(), issues.end(), [](GeometryIssue a, GeometryIssue b) {
    return static_cast<int>(a) < static_cast<int>(b);
  });
  issues.erase(std::unique(issues.begin(), issues.end()), issues.end());

  return issues;
}

}  // namespace auto_aim::core
