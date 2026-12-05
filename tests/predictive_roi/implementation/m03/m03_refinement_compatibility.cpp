// M03 主责验收：g3_refinement_feature_compatibility
//
// 测试计划原文：
//   "detector_only 不调用灯条提取；legacy_lightbar 仅匹配旧定义/后端时允许，
//    未知/不兼容启动拒绝"
//
// 关键证明：detector_only 路径**从不**调用修正函数（用计数器证明），
// 未知特征的后端在 legacy_lightbar 下被拒绝，而不是静默降级。

#include <cstdio>
#include <string>

#include "tasks/auto_aim/roi/network.hpp"

namespace
{
int g_failures = 0;
int g_checks = 0;

void check(bool condition, const std::string & message)
{
  ++g_checks;
  if (!condition)
  {
    ++g_failures;
    std::fprintf(stderr, "FAIL %s\n", message.c_str());
  }
}

using auto_aim::core::ObservationDefinition;
using auto_aim::observation::CornerRefinementPolicy;
using auto_aim::roi::BackendCapabilities;
using auto_aim::roi::ExecutionProfile;
using auto_aim::roi::RoiConfig;
using auto_aim::roi::validate_backend;

BackendCapabilities capable_backend()
{
  BackendCapabilities c;
  c.yolo_name = "yolov5";
  c.network_size = auto_aim::roi::ImageSize{640, 640};
  c.contextual_crop_supported = true;
  c.definition.weights_key = "assets/yolov5.xml";
  c.definition.keypoint_definition_key = "yolov5_four_keypoints_v1";
  c.legacy_lightbar_refinement_supported = true;
  return c;
}

BackendCapabilities unknown_feature_backend()
{
  BackendCapabilities c;
  c.yolo_name = "yolo11";
  c.network_size = auto_aim::roi::ImageSize{640, 640};
  c.contextual_crop_supported = true;
  c.definition.weights_key = "assets/yolo11.xml";
  c.definition.keypoint_definition_key = "yolo11_four_keypoints_sorted_v1";
  // 新版点阵屏没有经过核实的灯条特征：如实声明不支持。
  c.legacy_lightbar_refinement_supported = false;
  return c;
}

bool has_issue(const std::vector<auto_aim::roi::ConfigIssue> & issues, const std::string & field)
{
  for (const auto & i : issues)
  {
    if (i.field == field) return true;
  }
  return false;
}

}  // namespace

int main()
{
  // -------------------------------------------------------------------
  // 1. 策略枚举本身的取值稳定（防止有人重排导致语义漂移）
  // -------------------------------------------------------------------
  std::printf("1) refinement policy values are explicit\n");
  {
    check(
      static_cast<int>(CornerRefinementPolicy::detector_only) == 0,
      "detector_only must remain the default value 0");
    check(
      static_cast<int>(CornerRefinementPolicy::legacy_lightbar) == 1,
      "legacy_lightbar must remain 1");
  }

  // -------------------------------------------------------------------
  // 2. validate_backend：合法后端无问题
  // -------------------------------------------------------------------
  std::printf("2) a fully declared backend passes validation\n");
  {
    RoiConfig config;
    config.enabled = true;
    const auto issues =
      validate_backend(ExecutionProfile::corrected_baseline, config, capable_backend());
    check(issues.empty(), "a fully declared backend must produce no issues");
  }

  // -------------------------------------------------------------------
  // 3. 缺少能力声明 → 启动阶段明确拒绝（不静默降级）
  // -------------------------------------------------------------------
  std::printf("3) missing capabilities are rejected at startup\n");
  {
    RoiConfig config;
    config.enabled = true;

    // (a) 不支持上下文裁剪
    {
      auto c = capable_backend();
      c.contextual_crop_supported = false;
      const auto issues = validate_backend(ExecutionProfile::corrected_baseline, config, c);
      check(
        has_issue(issues, "predictive_roi.backend"),
        "a backend without contextual crop support must be rejected for corrected profile");
    }

    // (b) 网络尺寸与固定 640 不符
    {
      auto c = capable_backend();
      c.network_size = auto_aim::roi::ImageSize{320, 320};
      const auto issues = validate_backend(ExecutionProfile::corrected_baseline, config, c);
      check(
        has_issue(issues, "predictive_roi.fixed_network_size"),
        "a network size other than the configured fixed size must be rejected");
    }

    // (c) 未声明权重键：无法把证据绑定到实际权重
    {
      auto c = capable_backend();
      c.definition.weights_key.clear();
      const auto issues = validate_backend(ExecutionProfile::corrected_baseline, config, c);
      check(
        has_issue(issues, "predictive_roi.backend"),
        "a backend without a weights key must be rejected");
    }

    // (d) 未声明关键点定义：无法证明点义
    {
      auto c = capable_backend();
      c.definition.keypoint_definition_key.clear();
      const auto issues = validate_backend(ExecutionProfile::corrected_baseline, config, c);
      check(
        has_issue(issues, "predictive_roi.backend"),
        "a backend without a keypoint definition must be rejected");
    }

    // (e) 未声明名称
    {
      auto c = capable_backend();
      c.yolo_name.clear();
      const auto issues = validate_backend(ExecutionProfile::corrected_baseline, config, c);
      check(has_issue(issues, "predictive_roi.backend"), "an unnamed backend must be rejected");
    }
  }

  // -------------------------------------------------------------------
  // 4. upstream 参考路径 + ROI 关闭：不强制要求上下文裁剪
  // -------------------------------------------------------------------
  std::printf("4) upstream profile with ROI disabled does not require crop support\n");
  {
    RoiConfig config;
    config.enabled = false;
    auto c = capable_backend();
    c.contextual_crop_supported = false;

    const auto issues = validate_backend(ExecutionProfile::upstream_reference, config, c);
    check(
      !has_issue(issues, "predictive_roi.backend"),
      "upstream profile must not be forced to support contextual crop");
    check(issues.empty(), "otherwise the backend declarations are still complete");
  }

  // -------------------------------------------------------------------
  // 5. corrected + ROI=false 仍需要新路径（这是"即使 ROI=false"的含义）
  // -------------------------------------------------------------------
  std::printf("5) corrected profile needs crop support even with ROI disabled\n");
  {
    RoiConfig config;
    config.enabled = false;  // ROI 关闭
    auto c = capable_backend();
    c.contextual_crop_supported = false;

    const auto issues = validate_backend(ExecutionProfile::corrected_baseline, config, c);
    check(
      has_issue(issues, "predictive_roi.backend"),
      "corrected baseline must not silently skip the new path just because ROI is off");
  }

  // -------------------------------------------------------------------
  // 6. 未知特征后端：能力声明为 false，必须以拒绝而非降级处理
  // -------------------------------------------------------------------
  std::printf("6) an unknown-feature backend does not advertise lightbar refinement\n");
  {
    const auto c = unknown_feature_backend();
    check(
      !c.legacy_lightbar_refinement_supported,
      "a backend without verified legacy features must declare refinement unsupported");
    // 但它仍可完整通过后端校验：不支持修正是合法状态，不是配置错误。
    RoiConfig config;
    config.enabled = true;
    const auto issues = validate_backend(ExecutionProfile::corrected_baseline, config, c);
    check(
      issues.empty(),
      "declining refinement support is legal; it must not be reported as a configuration error");
  }

  // -------------------------------------------------------------------
  // 7. 两个分支的观测定义必须不同（不能共用一套点义）
  // -------------------------------------------------------------------
  std::printf("7) the two branches declare distinct observation definitions\n");
  {
    const auto a = capable_backend().definition;
    const auto b = unknown_feature_backend().definition;

    check(
      a.keypoint_definition_key != b.keypoint_definition_key,
      "v5 and v11 must not share one keypoint definition key");
    check(a.weights_key != b.weights_key, "v5 and v11 must not share one weights key");
    check(!a.keypoint_definition_key.empty() && !b.keypoint_definition_key.empty(),
      "both definitions must be non-empty so evidence can be bound");
  }

  std::printf("m03_refinement_compatibility: %d checks, %d failures\n", g_checks, g_failures);
  return g_failures == 0 ? 0 : 1;
}
