// M00 阶段3：离线核心的能力隔离验证（D-6）。
//
// 验证三件事：
//   1. 基线配置（corrected + ROI 关闭 + 无 G4）在核心库上**完全合法**；
//   2. 任何 G4 能力请求（不确定性/档位/校准噪声/局部模型）在缺少真实资产或
//      必需配置时都被**显式拒绝**，而不是静默降级或靠空实现通过；
//   3. 拒绝的原因是能力/资产/配置缺失，不是别的无关字段出错。
//
// 本测试链接真实核心库 m00_offline_core；G4 默认关闭，启用需要显式配置。

#include <cstdio>
#include <string>
#include <vector>

#include "tasks/auto_aim/roi/config.hpp"
#include "tasks/auto_aim/roi/pipeline.hpp"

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

bool has_issue(const std::vector<auto_aim::roi::ConfigIssue> & issues, const std::string & fragment)
{
  for (const auto & issue : issues)
    if (issue.field.find(fragment) != std::string::npos) return true;
  return false;
}

// 一份**完全合法**的 corrected 基线：所有必需阈值显式给出，G4 全关。
auto_aim::roi::PipelineConfig base_config()
{
  using auto_aim::core::ExecutionProfile;
  auto_aim::roi::PipelineConfig config;
  config.profile = ExecutionProfile::corrected_baseline;
  config.revision = "core-isolation-v1";

  config.frame_policy.max_pose_age = auto_aim::core::Seconds{0.02};
  config.frame_policy.max_alignment_error = auto_aim::core::Seconds{0.003};
  config.frame_policy.max_processing_age = auto_aim::core::Seconds{0.08};

  config.association.nis_upper_probability = 0.95;
  config.association.max_reprojection_error_px = 12.0;
  config.association.min_camera_depth_m = 0.05;
  config.association.max_observation_age = auto_aim::core::Seconds{0.08};

  // ROI 关闭：这是 U/C 全图基线，也是"只检测"默认状态。
  config.roi.enabled = false;
  return config;
}

auto_aim::roi::BackendCapabilities capable_backend()
{
  auto_aim::roi::BackendCapabilities backend;
  backend.contextual_crop_supported = true;
  backend.network_size = {640, 640};
  return backend;
}

}  // namespace

int main()
{
  const auto backend = capable_backend();

  // --- 1. 基线必须完全合法 ---
  const auto baseline = auto_aim::roi::validate_pipeline_config(base_config(), backend);
  check(baseline.empty(), "baseline corrected config with G4 off must validate cleanly");
  if (!baseline.empty())
  {
    for (const auto & issue : baseline)
      std::fprintf(stderr, "  baseline issue: %s: %s\n", issue.field.c_str(),
                   issue.message.c_str());
  }

  // --- 2. 逐个请求 G4 能力，必须全部被拒绝 ---
  {
    auto config = base_config();
    config.uncertainty.enabled = true;
    const auto issues = auto_aim::roi::validate_pipeline_config(config, backend);
    check(!issues.empty(), "enabling uncertainty must be rejected");
    check(
      has_issue(issues, "uncertainty.minimum_model_margin_px"),
      "rejection must name the missing conservative floor");
  }
  {
    auto config = base_config();
    config.resolution.enabled = true;
    const auto issues = auto_aim::roi::validate_pipeline_config(config, backend);
    check(!issues.empty(), "enabling input scheduling must be rejected");
    check(has_issue(issues, "input_schedule.enabled"), "rejection must name input_schedule.enabled");
  }
  {
    auto config = base_config();
    config.noise.calibrated_noise_enabled = true;
    const auto issues = auto_aim::roi::validate_pipeline_config(config, backend);
    check(!issues.empty(), "enabling calibrated noise must be rejected");
    check(has_issue(issues, "measurement_noise"), "rejection must name measurement_noise");
  }
  {
    auto config = base_config();
    config.localizer.enabled = true;
    const auto issues = auto_aim::roi::validate_pipeline_config(config, backend);
    check(!issues.empty(), "enabling local keypoint model must be rejected");
    check(has_issue(issues, "local_keypoint_model"), "rejection must name local_keypoint_model");
  }

  // --- 3. G4 关闭时，即使后端能力不足也不应因 G4 报错 ---
  {
    auto config = base_config();
    config.roi.enabled = true;
    // 补齐 ROI 所需阈值，使唯一变量是后端能力。
    config.roi.max_prior_age = auto_aim::core::Seconds{0.08};
    config.roi.max_prediction_dt = auto_aim::core::Seconds{0.08};
    config.roi.recover_after_miss = auto_aim::core::Seconds{0.04};
    config.roi.global_search_interval = auto_aim::core::Seconds{0.25};
    config.roi.padding_ratio = 1.5;
    config.roi.min_padding_px = 32;
    config.roi.min_crop_size = auto_aim::core::ImageSize{64, 64};
    config.roi.max_crop_area_ratio = 0.85;
    config.roi.min_camera_depth_m = 0.05;
    config.roi.miss_expansion_px_per_second = 800.0;

    auto_aim::roi::BackendCapabilities weak;  // 无裁剪能力
    const auto issues = auto_aim::roi::validate_pipeline_config(config, weak);
    check(
      has_issue(issues, "predictive_roi.enabled"),
      "ROI enabled on incapable backend must be rejected");
    // 但不能出现任何 G4 相关的误报。
    check(!has_issue(issues, "uncertainty."), "G4 off must not emit uncertainty issues");
    check(!has_issue(issues, "input_schedule"), "G4 off must not emit input_schedule issues");
    check(
      !has_issue(issues, "local_keypoint_model"),
      "G4 off must not emit localizer issues");
  }

  std::printf("m00_core_isolation: %d checks, %d failures\n", g_checks, g_failures);
  return g_failures == 0 ? 0 : 1;
}
