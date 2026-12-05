#ifndef AUTO_AIM__CORE__GEOMETRY_HPP
#define AUTO_AIM__CORE__GEOMETRY_HPP

// V3：几何资产与外观解耦；只有数据和声明，不实现点阵识别或求解器。
#include <array>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace auto_aim::core
{
using GeometryPointId = std::uint32_t;
enum class GeometryEvidence { unconfirmed, legacy_reference, confirmed };
enum class GeometryPolicy { require_confirmed, allow_legacy_reference };
enum class GeometryUse { deployment, legacy_compatibility_experiment };
enum class FeatureKind
{
  unspecified, legacy_lightbar_endpoints, rigid_panel_corners, fixed_markers, indexed_emitters
};
struct ObservationDefinition
{
  // 绑定实际权重和关键点语义；旧四点输出不能凭形状相同就解释成新屏角点。
  std::string weights_key, keypoint_definition_key;
};
struct ObjectFeaturePoint
{
  GeometryPointId id = 0;
  std::array<double, 3> position_armor_m{};
};
struct ArmorGeometry
{
  // PnP 点有明确物理 ID；声明可表达多点，不代表现有 v5/v11 已能输出多点。
  std::vector<ObjectFeaturePoint> pnp_object_points;
  // 搜索支撑区域可以不同于 PnP 特征，但必须在同一刚体坐标系和几何版本内。
  // 采用经确认的固定外形/保守包络，不能采用随显示内容变化的亮斑外接框。
  std::vector<std::array<double, 3>> roi_support_points_m;
  std::optional<double> pitch_rad;
  GeometryEvidence evidence = GeometryEvidence::unconfirmed;
  FeatureKind feature_kind = FeatureKind::unspecified;
  ObservationDefinition compatible_observation;
  std::string definition_key, class_mapping_key, rigid_frame_key;
  std::string armor_name, armor_type, target_model_revision, evidence_key;
};
struct GeometryCatalog
{
  std::string revision;
  std::vector<ArmorGeometry> definitions;
};
struct GeometryContext
{
  GeometryPolicy policy = GeometryPolicy::require_confirmed;
  GeometryUse use = GeometryUse::deployment;
  std::string compatibility_dataset_key;
  GeometryCatalog catalog;
};
enum class GeometryIssue
{
  none, unconfirmed, legacy_scope_mismatch, definition_mismatch, invalid_physical_points,
  unknown_correspondence, missing_roi_support, unconfirmed_mount, model_mismatch
};
struct GeometryReadiness
{
  bool allow_pnp = false, allow_predictive_projection = false;
  GeometryIssue pnp_issue = GeometryIssue::unconfirmed;
  GeometryIssue projection_issue = GeometryIssue::unconfirmed;
};
// 只声明：检查物点 ID/非退化、证据、安装姿态和支撑区域；未知量不以旧常数补齐。
// legacy_reference 仅允许已绑定旧权重/旧点序/旧模型的兼容性实验，不能授权新屏。
// confirmed 也必须兼容当前目标/安装模型；证据确认不表示已实现任意安装姿态的适配。
GeometryReadiness evaluate_geometry_readiness(
  const ArmorGeometry & geometry, const GeometryContext & context);
// 配置形状/重复定义检查；空目录允许检测采样，但不提供 PnP/ROI 几何资格。
std::vector<GeometryIssue> validate_geometry_catalog(const GeometryContext & context);
}  // namespace auto_aim::core
#endif
