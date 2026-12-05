// 目录校验与 readiness 边界。
//
// 关键：空目录是合法的（只检测采样），不是启动错误；
// 有定义时版本、ID、形状必须自洽。

#include <cmath>
#include <cstdio>
#include <string>

#include "tasks/auto_aim/core/geometry.hpp"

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

using namespace auto_aim::core;

bool contains(const std::vector<GeometryIssue> & issues, GeometryIssue issue)
{
  for (const auto & i : issues) {
    if (i == issue) return true;
  }
  return false;
}

ArmorGeometry base_geometry()
{
  ArmorGeometry g;
  g.pnp_object_points = {
    {0, {0.0, 0.115, 0.028}},
    {1, {0.0, -0.115, 0.028}},
    {2, {0.0, -0.115, -0.028}},
    {3, {0.0, 0.115, -0.028}}};
  g.roi_support_points_m = {{0, 0.115, 0.028}};
  g.pitch_rad = 15.0 * M_PI / 180.0;
  g.evidence = GeometryEvidence::confirmed;
  g.compatible_observation.weights_key = "w1";
  g.compatible_observation.keypoint_definition_key = "k1";
  g.definition_key = "def-a";
  g.armor_name = "three";
  g.armor_type = "small";
  return g;
}

GeometryContext base_context()
{
  GeometryContext c;
  c.catalog.revision = "rev-1";
  return c;
}

}  // namespace

int main()
{
  // -------------------------------------------------------------------
  // 1. 空目录：合法，无问题
  // -------------------------------------------------------------------
  std::printf("1) an empty catalog is legal (detection-only mode)\n");
  {
    GeometryContext c;
    c.catalog.revision = "rev-1";  // 空目录即使无定义也应允许
    const auto issues = validate_geometry_catalog(c);
    check(issues.empty(), "an empty catalog must produce no issues");
  }

  // -------------------------------------------------------------------
  // 2. 有定义时缺版本 → 报错
  // -------------------------------------------------------------------
  std::printf("2) a non-empty catalog requires a revision\n");
  {
    GeometryContext c;
    c.catalog.revision.clear();
    c.catalog.definitions = {base_geometry()};
    const auto issues = validate_geometry_catalog(c);
    check(
      contains(issues, GeometryIssue::model_mismatch),
      "a catalog with definitions but no revision must be rejected");
  }

  // -------------------------------------------------------------------
  // 3. definition_key 缺失 / 重复
  // -------------------------------------------------------------------
  std::printf("3) definition keys must be present and unique\n");
  {
    // (a) 缺失
    {
      GeometryContext c = base_context();
      auto g = base_geometry();
      g.definition_key.clear();
      c.catalog.definitions = {g};
      const auto issues = validate_geometry_catalog(c);
      check(
        contains(issues, GeometryIssue::definition_mismatch),
        "a definition without a key must be rejected");
    }
    // (b) 重复
    {
      GeometryContext c = base_context();
      auto a = base_geometry();
      auto b = base_geometry();
      b.armor_name = "four";  // 避免 (name,type) 重复掩盖 key 重复
      c.catalog.definitions = {a, b};
      const auto issues = validate_geometry_catalog(c);
      check(
        contains(issues, GeometryIssue::definition_mismatch),
        "two definitions sharing one key must be rejected");
    }
    // (c) 同一 (name,type) 两条定义
    {
      GeometryContext c = base_context();
      auto a = base_geometry();
      auto b = base_geometry();
      b.definition_key = "def-b";  // key 不同，但 name/type 相同
      c.catalog.definitions = {a, b};
      const auto issues = validate_geometry_catalog(c);
      check(
        contains(issues, GeometryIssue::definition_mismatch),
        "two definitions for the same (name,type) must be rejected");
    }
  }

  // -------------------------------------------------------------------
  // 4. 物点 ID 重复 / 共线 / 非有限
  // -------------------------------------------------------------------
  std::printf("4) catalog point shapes are validated\n");
  {
    // (a) ID 重复
    {
      GeometryContext c = base_context();
      auto g = base_geometry();
      g.pnp_object_points[2].id = 0;
      c.catalog.definitions = {g};
      check(
        contains(validate_geometry_catalog(c), GeometryIssue::invalid_physical_points),
        "duplicate point ids must be reported");
    }
    // (b) 共线
    {
      GeometryContext c = base_context();
      auto g = base_geometry();
      g.pnp_object_points = {
        {0, {0, 0, 0}}, {1, {0, 0.1, 0}}, {2, {0, 0.2, 0}}};
      c.catalog.definitions = {g};
      check(
        contains(validate_geometry_catalog(c), GeometryIssue::invalid_physical_points),
        "collinear points must be reported");
    }
    // (c) 非有限
    {
      GeometryContext c = base_context();
      auto g = base_geometry();
      g.pnp_object_points[0].position_armor_m[1] = std::nan("");
      c.catalog.definitions = {g};
      check(
        contains(validate_geometry_catalog(c), GeometryIssue::invalid_physical_points),
        "NaN coordinates must be reported");
    }
    // (d) 非有限支撑点
    {
      GeometryContext c = base_context();
      auto g = base_geometry();
      g.roi_support_points_m[0][0] = std::nan("");
      c.catalog.definitions = {g};
      check(
        contains(validate_geometry_catalog(c), GeometryIssue::invalid_physical_points),
        "NaN support points must be reported");
    }
    // (e) 非有限倾角
    {
      GeometryContext c = base_context();
      auto g = base_geometry();
      g.pitch_rad = std::nan("");
      c.catalog.definitions = {g};
      check(
        contains(validate_geometry_catalog(c), GeometryIssue::unconfirmed_mount),
        "a NaN pitch must be reported");
    }
  }

  // -------------------------------------------------------------------
  // 5. 完全合法的目录通过
  // -------------------------------------------------------------------
  std::printf("5) a fully valid catalog passes\n");
  {
    GeometryContext c = base_context();
    auto a = base_geometry();
    auto b = base_geometry();
    b.definition_key = "def-b";
    b.armor_name = "four";
    c.catalog.definitions = {a, b};
    const auto issues = validate_geometry_catalog(c);
    check(issues.empty(), "a self-consistent catalog must produce no issues");
  }

  // -------------------------------------------------------------------
  // 6. 校验只报一次同一问题（不刷屏）
  // -------------------------------------------------------------------
  std::printf("6) issues are reported once, not repeated per definition\n");
  {
    GeometryContext c = base_context();
    auto a = base_geometry();
    auto b = base_geometry();
    auto d = base_geometry();
    a.definition_key.clear();
    b.definition_key.clear();
    d.definition_key.clear();
    b.armor_name = "four";
    d.armor_name = "five";
    c.catalog.definitions = {a, b, d};

    const auto issues = validate_geometry_catalog(c);
    int count = 0;
    for (const auto & i : issues) {
      if (i == GeometryIssue::definition_mismatch) ++count;
    }
    check(count == 1, "the same issue must be deduplicated, got " + std::to_string(count));
  }

  std::printf("m04_catalog_validation: %d checks, %d failures\n", g_checks, g_failures);
  return g_failures == 0 ? 0 : 1;
}
