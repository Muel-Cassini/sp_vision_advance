// M04 主责验收：g0_geometry_definition_binding
//
// 测试计划的完成判定："合法和拒绝几何分支"、"未知物点不调用PnP"、
// "PnP物点/安装完整但无ROI支撑时 allow_pnp=true"。
//
// 关键证明：几何资格是逐项检查的，不靠单个枚举值放行。

#include <cmath>
#include <cstdio>
#include <string>

#include "tasks/auto_aim/core/geometry.hpp"
#include "tasks/auto_aim/observation/association.hpp"

namespace
{
int g_failures = 0;
int g_checks = 0;

void check(bool condition, const std::string & message)
{
  ++g_checks;
  if (!condition) {
    ++g_failures;
    std::fprintf(stderr, "FAIL %s\n", message.c_str());
  }
}

using auto_aim::core::ArmorGeometry;
using auto_aim::core::FeatureKind;
using auto_aim::core::GeometryContext;
using auto_aim::core::GeometryEvidence;
using auto_aim::core::GeometryIssue;
using auto_aim::core::GeometryPolicy;
using auto_aim::core::GeometryUse;
using auto_aim::core::ObjectFeaturePoint;
using auto_aim::core::ObservationDefinition;

// 一个四点刚性矩形（虚构合成屏，非真实新赛季资产）。
std::vector<ObjectFeaturePoint> rectangle_points()
{
  return {
    {0, {0.0, 0.115, 0.028}},
    {1, {0.0, -0.115, 0.028}},
    {2, {0.0, -0.115, -0.028}},
    {3, {0.0, 0.115, -0.028}},
  };
}

ArmorGeometry confirmed_geometry()
{
  ArmorGeometry g;
  g.pnp_object_points = rectangle_points();
  g.roi_support_points_m = {{0, 0.115, 0.028}, {0, -0.115, 0.028}, {0, -0.115, -0.028},
                            {0, 0.115, -0.028}};
  g.pitch_rad = 15.0 * M_PI / 180.0;
  g.evidence = GeometryEvidence::confirmed;
  g.feature_kind = FeatureKind::rigid_panel_corners;
  g.compatible_observation.weights_key = "synthetic_weights_v1";
  g.compatible_observation.keypoint_definition_key = "synthetic_corners_tl_tr_br_bl_v1";
  g.definition_key = "synthetic_small_armor";
  g.class_mapping_key = "armor_properties_v1";
  g.rigid_frame_key = "armor_rigid_v1";
  g.armor_name = "three";
  g.armor_type = "small";
  g.evidence_key = "synthetic_test_asset";
  return g;
}

GeometryContext deployment_context()
{
  GeometryContext c;
  c.policy = GeometryPolicy::require_confirmed;
  c.use = GeometryUse::deployment;
  c.catalog.revision = "test-rev-1";
  c.catalog.definitions = {confirmed_geometry()};
  return c;
}

}  // namespace

int main()
{
  // -------------------------------------------------------------------
  // 1. 完整 confirmed 资产：PnP 与投影都授予
  // -------------------------------------------------------------------
  std::printf("1) a complete confirmed asset grants both capabilities\n");
  {
    const auto r = auto_aim::core::evaluate_geometry_readiness(
      confirmed_geometry(), deployment_context());
    check(r.allow_pnp, "a confirmed, well-formed asset must allow PnP");
    check(r.allow_predictive_projection, "with support points it must allow projection");
    check(r.pnp_issue == GeometryIssue::none, "no PnP issue");
    check(r.projection_issue == GeometryIssue::none, "no projection issue");
  }

  // -------------------------------------------------------------------
  // 2. 缺 ROI 支撑：PnP 仍允许，投影不授予（契约 2 的核心）
  // -------------------------------------------------------------------
  std::printf("2) missing ROI support blocks projection but NOT PnP\n");
  {
    auto g = confirmed_geometry();
    g.roi_support_points_m.clear();

    const auto r = auto_aim::core::evaluate_geometry_readiness(g, deployment_context());
    check(r.allow_pnp, "missing ROI support must NOT block PnP");
    check(!r.allow_predictive_projection, "missing ROI support must block projection");
    check(
      r.projection_issue == GeometryIssue::missing_roi_support,
      "the projection issue must be missing_roi_support");
  }

  // -------------------------------------------------------------------
  // 3. 未知物点：不得授予 PnP
  // -------------------------------------------------------------------
  std::printf("3) unknown physical points must not grant PnP\n");
  {
    auto g = confirmed_geometry();
    g.pnp_object_points.clear();

    const auto r = auto_aim::core::evaluate_geometry_readiness(g, deployment_context());
    check(!r.allow_pnp, "no object points means no PnP");
    check(
      r.pnp_issue == GeometryIssue::unknown_correspondence,
      "the issue must be unknown_correspondence");
    // 投影也随之不可用（没有刚体点就无法定位支撑区域）。
    check(!r.allow_predictive_projection, "projection also unavailable without points");
  }

  // -------------------------------------------------------------------
  // 4. 物点 ID 重复 / 非有限 / 共线：全部拒绝
  // -------------------------------------------------------------------
  std::printf("4) invalid physical points are rejected\n");
  {
    // (a) ID 重复
    {
      auto g = confirmed_geometry();
      g.pnp_object_points[1].id = 0;
      const auto r = auto_aim::core::evaluate_geometry_readiness(g, deployment_context());
      check(!r.allow_pnp, "duplicate point ids must block PnP");
      check(
        r.pnp_issue == GeometryIssue::invalid_physical_points, "issue must be invalid points");
    }
    // (b) 非有限坐标
    {
      auto g = confirmed_geometry();
      g.pnp_object_points[2].position_armor_m[0] = std::nan("");
      const auto r = auto_aim::core::evaluate_geometry_readiness(g, deployment_context());
      check(!r.allow_pnp, "NaN coordinates must block PnP");
    }
    // (c) 共线（所有点在同一直线上，PnP 无唯一解）
    {
      auto g = confirmed_geometry();
      g.pnp_object_points = {
        {0, {0.0, 0.0, 0.0}}, {1, {0.0, 0.1, 0.0}}, {2, {0.0, 0.2, 0.0}}};
      const auto r = auto_aim::core::evaluate_geometry_readiness(g, deployment_context());
      check(!r.allow_pnp, "collinear points must block PnP (no unique pose)");
      check(
        r.pnp_issue == GeometryIssue::invalid_physical_points, "issue must be invalid points");
    }
    // (d) 点太少（<3）
    {
      auto g = confirmed_geometry();
      g.pnp_object_points = {{0, {0.0, 0.0, 0.0}}, {1, {0.0, 0.1, 0.0}}, {2, {0.01, 0.05, 0.0}}};
      const auto r = auto_aim::core::evaluate_geometry_readiness(g, deployment_context());
      check(r.allow_pnp, "three non-collinear points are enough to solve a pose");

      auto g2 = confirmed_geometry();
      g2.pnp_object_points = {{0, {0.0, 0.0, 0.0}}, {1, {0.0, 0.1, 0.0}}};
      const auto r2 = auto_aim::core::evaluate_geometry_readiness(g2, deployment_context());
      check(!r2.allow_pnp, "two points cannot determine a pose");
    }
  }

  // -------------------------------------------------------------------
  // 5. confirmed 但缺少权重/点义绑定 → 拒绝
  // -------------------------------------------------------------------
  std::printf("5) confirmed evidence still requires weight/keypoint binding\n");
  {
    auto g = confirmed_geometry();
    g.compatible_observation.weights_key.clear();
    const auto r = auto_aim::core::evaluate_geometry_readiness(g, deployment_context());
    check(!r.allow_pnp, "confirmed without a weights key must not pass");
    check(
      r.pnp_issue == GeometryIssue::definition_mismatch, "issue must be definition_mismatch");

    auto g2 = confirmed_geometry();
    g2.compatible_observation.keypoint_definition_key.clear();
    const auto r2 = auto_aim::core::evaluate_geometry_readiness(g2, deployment_context());
    check(!r2.allow_pnp, "confirmed without a keypoint definition must not pass");
  }

  // -------------------------------------------------------------------
  // 6. 倾角未知 → 安装姿态未确认
  // -------------------------------------------------------------------
  std::printf("6) unknown mounting pitch blocks PnP\n");
  {
    auto g = confirmed_geometry();
    g.pitch_rad.reset();
    const auto r = auto_aim::core::evaluate_geometry_readiness(g, deployment_context());
    check(!r.allow_pnp, "without a pitch the mount is unconfirmed");
    check(r.pnp_issue == GeometryIssue::unconfirmed_mount, "issue must be unconfirmed_mount");

    // 非有限的倾角同样拒绝。
    auto g2 = confirmed_geometry();
    g2.pitch_rad = std::nan("");
    const auto r2 = auto_aim::core::evaluate_geometry_readiness(g2, deployment_context());
    check(!r2.allow_pnp, "a NaN pitch must be rejected");
  }

  // -------------------------------------------------------------------
  // 7. legacy_reference：只在兼容性实验中允许
  // -------------------------------------------------------------------
  std::printf("7) legacy_reference is scoped to compatibility experiments only\n");
  {
    auto legacy = confirmed_geometry();
    legacy.evidence = GeometryEvidence::legacy_reference;

    // (a) 部署 + require_confirmed → 拒绝
    {
      const auto r = auto_aim::core::evaluate_geometry_readiness(legacy, deployment_context());
      check(!r.allow_pnp, "legacy geometry must NOT be usable for deployment");
      check(
        r.pnp_issue == GeometryIssue::legacy_scope_mismatch,
        "issue must be legacy_scope_mismatch");
    }

    // (b) 兼容性实验 + allow_legacy_reference + 数据集键 → 允许
    {
      GeometryContext c;
      c.policy = GeometryPolicy::allow_legacy_reference;
      c.use = GeometryUse::legacy_compatibility_experiment;
      c.compatibility_dataset_key = "old-season-dataset-a";
      c.catalog.revision = "test-rev-1";
      c.catalog.definitions = {legacy};

      const auto r = auto_aim::core::evaluate_geometry_readiness(legacy, c);
      check(r.allow_pnp, "legacy geometry is usable inside a scoped experiment");
    }

    // (c) 实验用途但缺数据集键 → 拒绝（无法限定范围）
    {
      GeometryContext c;
      c.policy = GeometryPolicy::allow_legacy_reference;
      c.use = GeometryUse::legacy_compatibility_experiment;
      c.compatibility_dataset_key.clear();
      c.catalog.revision = "test-rev-1";

      const auto r = auto_aim::core::evaluate_geometry_readiness(legacy, c);
      check(!r.allow_pnp, "without a dataset key the experiment scope is unbounded");
    }

    // (d) 部署用途即使 allow_legacy_reference 也拒绝。
    // 关键：这里必须**同时**给足其他条件（数据集键 + 版本），
    // 否则拒绝可能来自"缺数据集键"而不是"用途不符"，用例就失去区分力。
    {
      GeometryContext c;
      c.policy = GeometryPolicy::allow_legacy_reference;
      c.use = GeometryUse::deployment;
      c.compatibility_dataset_key = "old-season-dataset-a";  // 其他条件都满足
      c.catalog.revision = "test-rev-1";

      const auto r = auto_aim::core::evaluate_geometry_readiness(legacy, c);
      check(
        !r.allow_pnp,
        "deployment use must reject legacy geometry even when every other condition is met");
      check(
        r.pnp_issue == GeometryIssue::legacy_scope_mismatch,
        "and the reason must be the scope mismatch, not a missing dataset key");
    }

    // (e) 只有策略不匹配、用途与数据集都正确 → 仍拒绝（证明策略单独生效）
    {
      GeometryContext c;
      c.policy = GeometryPolicy::require_confirmed;      // 策略不允许
      c.use = GeometryUse::legacy_compatibility_experiment;  // 用途正确
      c.compatibility_dataset_key = "old-season-dataset-a";
      c.catalog.revision = "test-rev-1";

      const auto r = auto_aim::core::evaluate_geometry_readiness(legacy, c);
      check(!r.allow_pnp, "the policy gate alone must reject legacy geometry");
    }
  }

  // -------------------------------------------------------------------
  // 8. unconfirmed 证据：一律拒绝
  // -------------------------------------------------------------------
  std::printf("8) unconfirmed evidence never grants PnP\n");
  {
    auto g = confirmed_geometry();
    g.evidence = GeometryEvidence::unconfirmed;

    GeometryContext c = deployment_context();
    c.policy = GeometryPolicy::allow_legacy_reference;
    const auto r = auto_aim::core::evaluate_geometry_readiness(g, c);
    check(!r.allow_pnp, "an unconfirmed asset must never grant PnP");
    check(r.pnp_issue == GeometryIssue::unconfirmed, "issue must be unconfirmed");
  }

  // -------------------------------------------------------------------
  // 9. 目录版本缺失 → 拒绝（提交无法记录来源）
  // -------------------------------------------------------------------
  std::printf("9) an empty catalog revision blocks PnP\n");
  {
    GeometryContext c = deployment_context();
    c.catalog.revision.clear();
    const auto r = auto_aim::core::evaluate_geometry_readiness(confirmed_geometry(), c);
    check(!r.allow_pnp, "without a catalog revision the provenance is unknown");
    check(r.pnp_issue == GeometryIssue::model_mismatch, "issue must be model_mismatch");
  }

  // -------------------------------------------------------------------
  // 10. 支撑点非有限 → 只影响投影，不影响 PnP
  // -------------------------------------------------------------------
  std::printf("10) invalid support points only affect projection\n");
  {
    auto g = confirmed_geometry();
    g.roi_support_points_m[1][2] = std::nan("");

    const auto r = auto_aim::core::evaluate_geometry_readiness(g, deployment_context());
    check(r.allow_pnp, "bad ROI support points must not block PnP");
    check(!r.allow_predictive_projection, "they must block projection");
    check(
      r.projection_issue == GeometryIssue::invalid_physical_points,
      "projection issue must be invalid points");
  }

  // -------------------------------------------------------------------
  // 11. resolve_geometry：定义不匹配的观测被拒绝
  // -------------------------------------------------------------------
  std::printf("11) resolve_geometry rejects definition mismatches\n");
  {
    auto_aim::observation::ImageDetection observation;
    observation.id = 7;
    observation.classes.color_id = 0;
    observation.classes.mapping_key = "armor_properties_v1"; // explicit synthetic interpreter identity
    observation.classes.number_id = 3;  // -> three/small，与资产声明一致

    const auto context = deployment_context();

    // (a) 权重不匹配
    {
      ObservationDefinition def;
      def.weights_key = "some_other_weights";
      def.keypoint_definition_key = "synthetic_corners_tl_tr_br_bl_v1";
      const auto r = auto_aim::observation::resolve_geometry(observation, def, context);
      check(!r.geometry.has_value(), "a mismatched weights key must not resolve geometry");
      check(
        r.reason == auto_aim::observation::Rejection::geometry_definition_mismatch,
        "reason must be definition mismatch");
    }
    // (b) 点义不匹配
    {
      ObservationDefinition def;
      def.weights_key = "synthetic_weights_v1";
      def.keypoint_definition_key = "different_keypoint_order";
      const auto r = auto_aim::observation::resolve_geometry(observation, def, context);
      check(!r.geometry.has_value(), "a mismatched keypoint definition must not resolve");
    }
    // (c) 空定义
    {
      ObservationDefinition def;
      const auto r = auto_aim::observation::resolve_geometry(observation, def, context);
      check(!r.geometry.has_value(), "an empty definition must not resolve geometry");
    }
    // (d) 完全匹配 → 解析成功且授予 PnP
    {
      ObservationDefinition def;
      def.weights_key = "synthetic_weights_v1";
      def.keypoint_definition_key = "synthetic_corners_tl_tr_br_bl_v1";
      const auto r = auto_aim::observation::resolve_geometry(observation, def, context);
      check(r.geometry.has_value(), "a matching definition must resolve geometry");
      check(r.readiness.allow_pnp, "and grant PnP");
      check(r.reason == auto_aim::observation::Rejection::none, "with no rejection reason");
      check(r.observation_id == 7, "the observation id must be preserved");
    }
    // (e) 空目录：可检测但无几何资格（不抛异常）
    {
      GeometryContext empty;
      empty.catalog.revision = "rev-empty";
      ObservationDefinition def;
      def.weights_key = "synthetic_weights_v1";
      def.keypoint_definition_key = "synthetic_corners_tl_tr_br_bl_v1";
      const auto r = auto_aim::observation::resolve_geometry(observation, def, empty);
      check(!r.geometry.has_value(), "an empty catalog resolves nothing");
      check(
        r.reason == auto_aim::observation::Rejection::geometry_unconfirmed,
        "an empty catalog reports unconfirmed, not a crash");
    }
  }

  // -------------------------------------------------------------------
  // 12. 类别不匹配必须拒绝（几何只属于它声明的那个类别）
  // -------------------------------------------------------------------
  std::printf("12) a class mismatch is rejected, not silently solved\n");
  {
    const auto context = deployment_context();  // 资产声明 three/small

    auto_aim::core::ObservationDefinition def;
    def.weights_key = "synthetic_weights_v1";
    def.keypoint_definition_key = "synthetic_corners_tl_tr_br_bl_v1";

    // (a) v5 号码 2 → two/small，与资产的 three 不符。
    {
      auto_aim::observation::ImageDetection d;
      d.id = 21;
      d.classes.color_id = 0;
      d.classes.mapping_key = "armor_properties_v1"; // explicit synthetic interpreter identity
      d.classes.number_id = 2;  // two
      const auto r = auto_aim::observation::resolve_geometry(d, def, context);
      check(!r.geometry.has_value(), "a two-armor must not be solved with three-armor geometry");
      check(
        r.reason == auto_aim::observation::Rejection::geometry_definition_mismatch,
        "the reason must be a definition mismatch");
    }
    // (b) 匹配的号码 3 → three/small，通过（对照，证明 (a) 不是恒失败）
    {
      auto_aim::observation::ImageDetection d;
      d.id = 22;
      d.classes.color_id = 0;
      d.classes.mapping_key = "armor_properties_v1"; // explicit synthetic interpreter identity
      d.classes.number_id = 3;  // three
      const auto r = auto_aim::observation::resolve_geometry(d, def, context);
      check(r.geometry.has_value(), "the matching class must resolve");
      check(r.readiness.allow_pnp, "and grant PnP");
    }
    // (c) v11 单一类别 ID 指向别的装甲 → 拒绝
    {
      auto_aim::observation::ImageDetection d;
      d.id = 23;
      d.classes.mapping_key = "armor_properties_v1"; // explicit synthetic interpreter identity
      d.classes.class_id = 0;  // armor_properties[0] = blue/sentry/small
      const auto r = auto_aim::observation::resolve_geometry(d, def, context);
      check(
        !r.geometry.has_value(),
        "a v11 class id resolving to another armor must not match three/small geometry");
    }
    // (d) 未知类别（无任何类别信息）→ 拒绝
    {
      auto_aim::observation::ImageDetection d;
      d.id = 24;  // 没有任何 class_id/number_id
      const auto r = auto_aim::observation::resolve_geometry(d, def, context);
      check(
        !r.geometry.has_value(),
        "an observation with no class evidence must not be assumed to match");
    }
  }

  std::printf("m04_geometry_binding: %d checks, %d failures\n", g_checks, g_failures);
  return g_failures == 0 ? 0 : 1;
}
