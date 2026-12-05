// M00 阶段2：配置加载与启动门控的真实行为测试。
//
// 覆盖验收目标：g3_baseline_profile_regression 的两个负例分支
//   (a) upstream_reference + ROI=true 必须被拒绝；
//   (b) 后端不支持 ROI 时不得静默降级。
// 这两项不依赖 C/R 闭环，是 TEST_PLAN 中 M00 可独立完成的部分。
//
// 同时验证 CONTRACT_DECISIONS D-7b 的解析规则：
//   缺失 optional 不填默认值、重复键报错、未知枚举报错、范围越界报错、
//   unconfirmed 不被升级为 confirmed。
//
// 这里链接的是真实实现（roi/config.cpp、runtime/configuration.cpp），
// 不是测试替身。

#include <yaml-cpp/yaml.h>

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <functional>
#include <stdexcept>
#include <string>
#include <vector>

#include "tasks/auto_aim/roi/config.hpp"
#include "tasks/auto_aim/roi/pipeline.hpp"
#include "tasks/auto_aim/runtime/frame_processor.hpp"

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

using auto_aim::roi::ConfigIssue;
using auto_aim::roi::PipelineConfig;
using auto_aim::roi::RoiConfig;
using auto_aim::roi::SampleConfig;
using auto_aim::core::ExecutionProfile;

// ---------------------------------------------------------------- 测试夹具
// 把 YAML 文本写到临时文件，供 load_* 真实读取。
class TempYaml
{
public:
  explicit TempYaml(const std::string & content)
  {
    static int counter = 0;
    // 使用仓库根下的绝对路径：CTest 的工作目录是构建目录，相对路径会失效。
    path_ = std::string(M00_REPOSITORY_ROOT) + "/build/implementation-m00/m00_fixture_" +
            std::to_string(counter++) + ".yaml";
    std::ofstream out(path_);
    if (!out) throw std::runtime_error("cannot create fixture: " + path_);
    out << content;
  }
  ~TempYaml()
  {
    if (!path_.empty()) std::remove(path_.c_str());
  }
  const std::string & path() const { return path_; }

private:
  std::string path_;
};

bool has_issue(const std::vector<ConfigIssue> & issues, const std::string & field_fragment)
{
  for (const auto & issue : issues)
    if (issue.field.find(field_fragment) != std::string::npos) return true;
  return false;
}

bool throws(const std::function<void()> & action, std::string * message = nullptr)
{
  try
  {
    action();
    return false;
  }
  catch (const std::exception & error)
  {
    if (message) *message = error.what();
    return true;
  }
}

// 一份"ROI 全量显式、corrected 基线"的合法配置文本（用于正例）。
const char * kValidCorrectedYaml = R"(
pipeline:
  profile: corrected_baseline
  revision: m00-test-v1
frame_policy:
  observation_time_policy: require_verified
  crop_time_policy: require_verified
  max_pose_age_ms: 20
  max_alignment_error_ms: 3
  max_processing_age_ms: 80
association:
  nis_upper_probability: 0.95
  max_reprojection_error_px: 12.0
  min_camera_depth_m: 0.05
  max_observation_age_ms: 80
geometry:
  policy: require_confirmed
  use: deployment
  catalog_revision: null
  definitions: []
localization:
  corner_refinement: detector_only
predictive_roi:
  enabled: true
  max_prior_age_ms: 80
  max_prediction_dt_ms: 80
  recover_after_miss_ms: 40
  global_search_interval_ms: 250
  padding_ratio: 1.5
  min_padding_px: 32
  min_crop_width: 64
  min_crop_height: 64
  max_crop_area_ratio: 0.85
  min_camera_depth_m: 0.05
  miss_expansion_px_per_second: 800
  fixed_network_width: 640
  fixed_network_height: 640
)";

// =========================================================================
// 1. 正例：合法配置能被真实解析，且字段值正确换算
// =========================================================================
void test_valid_config_parses()
{
  TempYaml fixture(kValidCorrectedYaml);
  const PipelineConfig config = auto_aim::roi::load_pipeline_config(fixture.path());

  check(config.profile == ExecutionProfile::corrected_baseline, "profile must decode");
  check(config.revision == "m00-test-v1", "revision must be read");
  check(config.roi.enabled, "roi.enabled must be true");
  check(config.roi.fixed_network_size.width == 640, "fixed network width 640");
  check(config.roi.fixed_network_size.height == 640, "fixed network height 640");

  // 毫秒 -> 秒的换算必须精确。
  check(config.roi.max_prior_age.has_value(), "max_prior_age must be set");
  if (config.roi.max_prior_age.has_value())
    check(std::abs(config.roi.max_prior_age->count() - 0.080) < 1e-12, "80ms must become 0.080s");
  if (config.roi.global_search_interval.has_value())
    check(
      std::abs(config.roi.global_search_interval->count() - 0.25) < 1e-12,
      "250ms must become 0.25s");
  check(config.roi.min_crop_size.has_value(), "min_crop_size must be assembled from w/h");
  if (config.roi.min_crop_size.has_value())
  {
    check(config.roi.min_crop_size->width == 64, "min_crop width");
    check(config.roi.min_crop_size->height == 64, "min_crop height");
  }

  check(config.association.nis_upper_probability.has_value(), "NIS probability read");
  check(config.association.max_reprojection_error_px.has_value(), "reprojection threshold read");
  check(config.geometry.catalog.definitions.empty(), "empty geometry definitions stay empty");

  // 这份合法配置必须通过启动校验（后端能力给足）。
  auto_aim::roi::BackendCapabilities backend;
  backend.contextual_crop_supported = true;
  backend.network_size = {640, 640};
  const auto issues = auto_aim::roi::validate_pipeline_config(config, backend);
  check(issues.empty(), "a fully specified corrected config must validate cleanly");
  if (!issues.empty())
  {
    for (const auto & issue : issues)
      std::fprintf(stderr, "  unexpected issue: %s: %s\n", issue.field.c_str(),
                   issue.message.c_str());
  }
}

// =========================================================================
// 2. g3_baseline_profile_regression 负例 (a)：upstream + ROI=true 必须拒绝
// =========================================================================
void test_upstream_plus_roi_rejected()
{
  // 用同一份合法 ROI 配置，只把 profile 改成 upstream。
  std::string text = kValidCorrectedYaml;
  const std::string from = "profile: corrected_baseline";
  const std::string to = "profile: upstream_reference";
  text.replace(text.find(from), from.size(), to);

  TempYaml fixture(text);
  const PipelineConfig config = auto_aim::roi::load_pipeline_config(fixture.path());
  check(config.profile == ExecutionProfile::upstream_reference, "profile must be upstream");
  check(config.roi.enabled, "roi must still be enabled");

  auto_aim::roi::BackendCapabilities backend;
  backend.contextual_crop_supported = true;
  backend.network_size = {640, 640};

  const auto issues = auto_aim::roi::validate_pipeline_config(config, backend);
  check(
    has_issue(issues, "pipeline.profile"),
    "upstream_reference + roi.enabled must be rejected at pipeline.profile");

  // 反向对照：同样后端能力下，corrected + ROI 不应被这条规则拒绝。
  PipelineConfig corrected = config;
  corrected.profile = ExecutionProfile::corrected_baseline;
  const auto corrected_issues = auto_aim::roi::validate_pipeline_config(corrected, backend);
  check(
    !has_issue(corrected_issues, "pipeline.profile"),
    "corrected_baseline + roi.enabled must not be rejected by the profile rule");
}

// =========================================================================
// 3. g3_baseline_profile_regression 负例 (b)：不支持的后端不得静默降级
// =========================================================================
void test_unsupported_backend_rejected_not_downgraded()
{
  TempYaml fixture(kValidCorrectedYaml);
  const PipelineConfig config = auto_aim::roi::load_pipeline_config(fixture.path());

  // (i) 后端完全不支持上下文裁剪。
  {
    auto_aim::roi::BackendCapabilities backend;  // 默认 contextual_crop_supported=false
    backend.network_size = {640, 640};
    const auto issues = auto_aim::roi::validate_pipeline_config(config, backend);
    check(
      has_issue(issues, "predictive_roi.enabled"),
      "backend without contextual crop must reject ROI instead of falling back to full frame");
  }

  // (ii) 后端支持裁剪但网络尺寸不是 640。
  {
    auto_aim::roi::BackendCapabilities backend;
    backend.contextual_crop_supported = true;
    backend.network_size = {320, 320};
    const auto issues = auto_aim::roi::validate_pipeline_config(config, backend);
    check(
      has_issue(issues, "fixed_network_size"),
      "backend network size mismatch must be rejected, not silently downgraded");
  }

  // (iii) ROI 关闭时，同样"不支持"的后端不应被这条规则拒绝。
  {
    PipelineConfig roi_off = config;
    roi_off.roi.enabled = false;
    auto_aim::roi::BackendCapabilities backend;
    const auto issues = auto_aim::roi::validate_pipeline_config(roi_off, backend);
    check(
      !has_issue(issues, "predictive_roi.enabled"),
      "roi disabled must not be gated on backend ROI capability");
  }
}

// =========================================================================
// 4. D-7b：缺失 optional 必须在 enabled 时报错，不得用默认值激活
// =========================================================================
void test_missing_thresholds_detected()
{
  // 只打开 enabled，其余阈值全部省略。
  const char * partial = R"(
predictive_roi:
  enabled: true
)";
  TempYaml fixture(partial);
  const RoiConfig roi = auto_aim::roi::load_config(fixture.path());

  check(roi.enabled, "enabled must be parsed");
  // 关键：缺失字段必须仍是 nullopt，不能被填成"安全默认值"。
  check(!roi.max_prior_age.has_value(), "missing max_prior_age must stay empty");
  check(!roi.padding_ratio.has_value(), "missing padding_ratio must stay empty");
  check(!roi.min_camera_depth_m.has_value(), "missing min_camera_depth_m must stay empty");
  check(!roi.min_crop_size.has_value(), "missing min_crop_size must stay empty");

  const auto issues = auto_aim::roi::validate_config(roi);
  check(!issues.empty(), "enabled ROI with missing thresholds must produce issues");
  check(has_issue(issues, "max_prior_age_ms"), "must report missing max_prior_age_ms");
  check(has_issue(issues, "padding_ratio"), "must report missing padding_ratio");
  check(has_issue(issues, "min_crop_size"), "must report missing min_crop_size");

  // 反向对照：enabled=false 时同样的空配置必须合法（默认状态）。
  RoiConfig disabled = roi;
  disabled.enabled = false;
  check(
    auto_aim::roi::validate_config(disabled).empty(),
    "disabled ROI with no thresholds must be valid (that is the default state)");
}

// =========================================================================
// 5. D-7b：重复键必须被拒绝
// =========================================================================
void test_duplicate_keys_rejected()
{
  const char * duplicated = R"(
predictive_roi:
  enabled: false
  enabled: true
)";
  TempYaml fixture(duplicated);
  std::string message;
  check(
    throws([&] { auto_aim::roi::load_config(fixture.path()); }, &message),
    "duplicate keys must be rejected at load time");
  check(
    message.find("duplicate") != std::string::npos,
    "duplicate-key error must say so, got: " + message);
}

// =========================================================================
// 6. 未知枚举值必须报错，不能落到默认值
// =========================================================================
void test_unknown_enum_rejected()
{
  const char * bad_profile = R"(
pipeline:
  profile: not_a_real_profile
)";
  TempYaml fixture(bad_profile);
  std::string message;
  check(
    throws([&] { auto_aim::roi::load_pipeline_config(fixture.path()); }, &message),
    "unknown profile must be rejected");
  check(
    message.find("pipeline.profile") != std::string::npos,
    "unknown-profile error must name the field, got: " + message);
}

// =========================================================================
// 7. 范围越界必须报错
// =========================================================================
void test_out_of_range_rejected()
{
  // padding_ratio 是负值。
  {
    const char * text = R"(
predictive_roi:
  enabled: true
  max_prior_age_ms: 80
  max_prediction_dt_ms: 80
  recover_after_miss_ms: 40
  global_search_interval_ms: 250
  padding_ratio: -1.0
  min_padding_px: 32
  min_crop_width: 64
  min_crop_height: 64
  max_crop_area_ratio: 0.85
  min_camera_depth_m: 0.05
  miss_expansion_px_per_second: 800
  fixed_network_width: 640
  fixed_network_height: 640
)";
    TempYaml fixture(text);
    const RoiConfig roi = auto_aim::roi::load_config(fixture.path());
    check(roi.padding_ratio.has_value() && *roi.padding_ratio < 0.0, "negative ratio parsed");
    check(
      has_issue(auto_aim::roi::validate_config(roi), "padding_ratio"),
      "negative padding_ratio must be rejected");
  }

  // max_crop_area_ratio > 1 无意义（裁剪比整图还大）。
  {
    const char * text = R"(
predictive_roi:
  enabled: true
  max_prior_age_ms: 80
  max_prediction_dt_ms: 80
  recover_after_miss_ms: 40
  global_search_interval_ms: 250
  padding_ratio: 1.5
  min_padding_px: 32
  min_crop_width: 64
  min_crop_height: 64
  max_crop_area_ratio: 1.5
  min_camera_depth_m: 0.05
  miss_expansion_px_per_second: 800
  fixed_network_width: 640
  fixed_network_height: 640
)";
    TempYaml fixture(text);
    const RoiConfig roi = auto_aim::roi::load_config(fixture.path());
    check(
      has_issue(auto_aim::roi::validate_config(roi), "max_crop_area_ratio"),
      "max_crop_area_ratio > 1 must be rejected");
  }

  // G3 只支持 640：给一个 320 必须失败。
  {
    const char * text = R"(
predictive_roi:
  enabled: true
  max_prior_age_ms: 80
  max_prediction_dt_ms: 80
  recover_after_miss_ms: 40
  global_search_interval_ms: 250
  padding_ratio: 1.5
  min_padding_px: 32
  min_crop_width: 64
  min_crop_height: 64
  max_crop_area_ratio: 0.85
  min_camera_depth_m: 0.05
  miss_expansion_px_per_second: 800
  fixed_network_width: 320
  fixed_network_height: 320
)";
    TempYaml fixture(text);
    const RoiConfig roi = auto_aim::roi::load_config(fixture.path());
    check(
      has_issue(auto_aim::roi::validate_config(roi), "fixed_network"),
      "non-640 fixed network size must be rejected for G3");
  }
}

// =========================================================================
// 8. G4 请求启用但未构建，必须以错误拒绝（D-6：不得填假算法）
// =========================================================================
void test_g4_request_rejected()
{
  auto_aim::roi::BackendCapabilities backend;
  backend.contextual_crop_supported = true;
  backend.network_size = {640, 640};

  // (i) 不确定性边界
  {
    TempYaml fixture(kValidCorrectedYaml);
    PipelineConfig config = auto_aim::roi::load_pipeline_config(fixture.path());
    config.uncertainty.enabled = true;
    const auto issues = auto_aim::roi::validate_pipeline_config(config, backend);
    check(
      has_issue(issues, "uncertainty.minimum_model_margin_px"),
      "enabling uncertainty bounds without the required conservative floor must be rejected");
  }

  // (ii) 输入档位（即使给了完整的档位参数也必须拒绝，因为未编译）
  {
    TempYaml fixture(kValidCorrectedYaml);
    PipelineConfig config = auto_aim::roi::load_pipeline_config(fixture.path());
    config.resolution.enabled = true;
    config.resolution.full_search_variant_key = "full-640";
    config.resolution.minimum_feature_span_network_px = 8.0;
    config.resolution.minimum_hold_time = auto_aim::core::Seconds{0.2};
    config.resolution.maximum_quality_age = auto_aim::core::Seconds{0.3};
    const auto issues = auto_aim::roi::validate_pipeline_config(config, backend);
    check(
      has_issue(issues, "input_schedule.enabled"),
      "G4 input scheduling is not built; enabling it must fail rather than fake an algorithm");
  }

  // (iii) 校准噪声
  {
    TempYaml fixture(kValidCorrectedYaml);
    PipelineConfig config = auto_aim::roi::load_pipeline_config(fixture.path());
    config.noise.calibrated_noise_enabled = true;
    const auto issues = auto_aim::roi::validate_pipeline_config(config, backend);
    check(
      has_issue(issues, "measurement_noise"),
      "calibrated noise without an independent asset must be rejected");
  }

  // (iv) 局部定位模型
  {
    TempYaml fixture(kValidCorrectedYaml);
    PipelineConfig config = auto_aim::roi::load_pipeline_config(fixture.path());
    config.localizer.enabled = true;
    const auto issues = auto_aim::roi::validate_pipeline_config(config, backend);
    check(
      has_issue(issues, "local_keypoint_model"),
      "G4 localizer is not built; enabling it must fail");
  }
}

// =========================================================================
// 9. 几何证据不得被配置升级（契约 2/3）
// =========================================================================
void test_geometry_evidence_not_upgraded()
{
  // (i) 省略 evidence 字段时必须保持 unconfirmed。
  {
    const char * text = R"(
geometry:
  policy: require_confirmed
  definitions:
    - definition_key: screen_a
      pnp_object_points: []
)";
    TempYaml fixture(text);
    const PipelineConfig config = auto_aim::roi::load_pipeline_config(fixture.path());
    check(config.geometry.catalog.definitions.size() == 1, "one definition parsed");
    if (!config.geometry.catalog.definitions.empty())
    {
      check(
        config.geometry.catalog.definitions[0].evidence ==
          auto_aim::core::GeometryEvidence::unconfirmed,
        "omitted evidence must stay unconfirmed, never be upgraded to confirmed");
    }
  }

  // (ii) 声称 confirmed 却缺证据键/物点，必须被拒绝。
  {
    const char * text = R"(
pipeline:
  profile: corrected_baseline
  revision: v1
geometry:
  policy: require_confirmed
  definitions:
    - definition_key: screen_a
      evidence: confirmed
      pnp_object_points: []
)";
    TempYaml fixture(text);
    PipelineConfig config = auto_aim::roi::load_pipeline_config(fixture.path());
    auto_aim::roi::BackendCapabilities backend;
    backend.contextual_crop_supported = true;
    backend.network_size = {640, 640};
    const auto issues = auto_aim::roi::validate_pipeline_config(config, backend);
    check(
      has_issue(issues, "evidence_key"),
      "confirmed geometry without evidence key must be rejected");
    check(
      has_issue(issues, "pnp_object_points"),
      "confirmed geometry without physical points must be rejected");
  }

  // (iii) legacy_reference 必须在 allow_legacy_reference 下才允许。
  {
    const char * text = R"(
geometry:
  policy: require_confirmed
  definitions:
    - definition_key: old_screen
      evidence: legacy_reference
)";
    TempYaml fixture(text);
    const PipelineConfig config = auto_aim::roi::load_pipeline_config(fixture.path());
    const auto issues = auto_aim::roi::validate_pipeline_config(
      config, auto_aim::roi::BackendCapabilities{});
    check(
      has_issue(issues, "definitions[0].evidence"),
      "legacy_reference geometry under require_confirmed must be rejected");
  }

  // (iv) allow_legacy_reference 搭配 deployment 用途必须被拒绝。
  {
    const char * text = R"(
geometry:
  policy: allow_legacy_reference
  use: deployment
)";
    TempYaml fixture(text);
    const PipelineConfig config = auto_aim::roi::load_pipeline_config(fixture.path());
    const auto issues = auto_aim::roi::validate_pipeline_config(
      config, auto_aim::roi::BackendCapabilities{});
    check(
      has_issue(issues, "geometry.use"),
      "allow_legacy_reference with deployment use must be rejected");
  }
}

// =========================================================================
// 10. 采样配置：四项上限（契约 14）
// =========================================================================
void test_sample_limits()
{
  // (i) 启用但无上限。
  {
    const char * text = R"(
roi_samples:
  enabled: true
  output_directory: build/samples
)";
    TempYaml fixture(text);
    const auto config = auto_aim::roi::load_config(fixture.path());
    (void)config;  // load_config 只读 predictive_roi 段
  }

  // 采样段由 load_runtime_config 读取，这里直接构造结构体验证校验函数。
  {
    SampleConfig sample;
    sample.enabled = true;
    sample.output_directory = "build/samples";
    const auto issues = auto_aim::roi::validate_sample_config(sample);
    check(has_issue(issues, "max_total_bytes"), "enabled sampling requires max_total_bytes");
    check(has_issue(issues, "max_events"), "enabled sampling requires max_events");
    check(has_issue(issues, "max_buffer_bytes"), "enabled sampling requires max_buffer_bytes");
    check(has_issue(issues, "max_buffer_frames"), "enabled sampling requires max_buffer_frames");

    // (ii) 补齐后应通过。
    sample.max_total_bytes = 1u << 30;
    sample.max_events = 200;
    sample.max_buffer_bytes = 64u << 20;
    sample.max_buffer_frames = 128;
    sample.pre_event_duration = auto_aim::core::Seconds{0.2};
    sample.post_event_duration = auto_aim::core::Seconds{0.3};
    check(
      auto_aim::roi::validate_sample_config(sample).empty(),
      "sampling with all limits and durations must validate");

    // (iii) 缓冲区大于磁盘上限不合理。
    sample.max_buffer_bytes = 2ull << 30;
    check(
      has_issue(auto_aim::roi::validate_sample_config(sample), "max_buffer_bytes"),
      "buffer larger than total disk budget must be rejected");
  }
}

// =========================================================================
// 11. RuntimeConfig：不可变返回 + 时间标定证据要求
// =========================================================================
void test_runtime_config()
{
  const char * text = R"(
pipeline:
  profile: corrected_baseline
  revision: rt-v1
frame_policy:
  max_pose_age_ms: 20
  max_alignment_error_ms: 3
  max_processing_age_ms: 80
association:
  nis_upper_probability: 0.95
  max_reprojection_error_px: 12.0
  min_camera_depth_m: 0.05
  max_observation_age_ms: 80
predictive_roi:
  enabled: false
control:
  allow_prediction_only: false
  maximum_observation_age_ms: 80
time_calibration:
  camera_receive_minus_exposure_ms: null
  evidence_key: null
)";
  TempYaml fixture(text);
  auto config = auto_aim::runtime::load_runtime_config(fixture.path());

  check(config != nullptr, "runtime config must be returned");
  check(config->pipeline.revision == "rt-v1", "revision must be read");
  check(!config->pipeline.roi.enabled, "roi must default to disabled here");
  check(config->control.maximum_observation_age.has_value(), "control age must be read");
  // 时间标定缺证据时必须保持空，不能填 0。
  check(
    !config->timing.camera_receive_minus_exposure.has_value(),
    "null exposure offset must stay empty, not become zero");
  check(!config->timing.evidence_key.empty() == false, "null evidence key must stay empty");

  // 返回类型是 shared_ptr<const ...>：编译期保证不可写。
  static_assert(
    std::is_const<typename std::remove_reference<decltype(*config)>::type>::value,
    "load_runtime_config must return a const view");

  const auto issues =
    auto_aim::runtime::validate_runtime_config(*config, auto_aim::roi::BackendCapabilities{});
  // Corrected full-frame detection still needs a real detect_frame backend.
  check(has_issue(issues, "predictive_roi.backend"),
    "corrected full frame rejects missing backend capability even with ROI disabled");
  auto upstream = *config;
  upstream.pipeline.profile = ExecutionProfile::upstream_reference;
  check(!has_issue(auto_aim::runtime::validate_runtime_config(upstream, {}), "predictive_roi.backend"),
    "upstream retains its original detector capability contract");
}

// =========================================================================
// 12. 时间标定给了数值却没有证据键，必须被拒绝
// =========================================================================
void test_timing_offset_requires_evidence()
{
  const char * text = R"(
pipeline:
  profile: upstream_reference
time_calibration:
  camera_receive_minus_exposure_ms: 8.0
  evidence_key: null
)";
  TempYaml fixture(text);
  auto config = auto_aim::runtime::load_runtime_config(fixture.path());
  check(
    config->timing.camera_receive_minus_exposure.has_value(),
    "offset value must be parsed");
  check(
    std::abs(config->timing.camera_receive_minus_exposure->count() - 0.008) < 1e-12,
    "8ms must become 0.008s");

  const auto issues =
    auto_aim::runtime::validate_runtime_config(*config, auto_aim::roi::BackendCapabilities{});
  check(
    has_issue(issues, "time_calibration.evidence_key"),
    "a configured time offset without an evidence key must be rejected");
}

// =========================================================================
// 13. 初始化规则：未知量不得靠旧常数补齐（契约 2）
// =========================================================================
void test_initialization_rules_require_evidence()
{
  const char * text = R"(
pipeline:
  profile: upstream_reference
initialization:
  model_rules:
    - model_kind: unknown
)";
  TempYaml fixture(text);
  auto config = auto_aim::runtime::load_runtime_config(fixture.path());
  check(config->initialization.model_rules.size() == 1, "one model rule parsed");

  const auto issues =
    auto_aim::runtime::validate_runtime_config(*config, auto_aim::roi::BackendCapabilities{});
  check(has_issue(issues, "model_kind"), "unknown model kind must be rejected");
  check(has_issue(issues, "armor_count"), "missing armor count must be rejected");
  check(has_issue(issues, "initial_radius_m"), "missing initial radius must be rejected");
  check(has_issue(issues, "p0_diagonal"), "missing P0 must be rejected");
  check(has_issue(issues, "evidence_key"), "missing evidence key must be rejected");

  // 反向对照：空 model_rules 是合法默认（检测采样模式）。
  const char * empty_rules = R"(
pipeline:
  profile: upstream_reference
initialization:
  model_rules: []
)";
  TempYaml empty_fixture(empty_rules);
  auto empty_config = auto_aim::runtime::load_runtime_config(empty_fixture.path());
  check(empty_config->initialization.model_rules.empty(), "empty model_rules stays empty");
  const auto empty_issues = auto_aim::runtime::validate_runtime_config(
    *empty_config, auto_aim::roi::BackendCapabilities{});
  check(
    !has_issue(empty_issues, "model_rules"),
    "empty model_rules must be a legal detection-only configuration");
}

// =========================================================================
// 14. 真实审阅配置：能在当前（无资产）状态下启动为"仅检测"
// =========================================================================
void test_review_yaml_loads()
{
  const std::string path =
    std::string(M00_REPOSITORY_ROOT) + "/configs/predictive_roi.review.yaml";
  auto config = auto_aim::runtime::load_runtime_config(path);
  check(config != nullptr, "review yaml must load");
  check(
    config->pipeline.profile == ExecutionProfile::corrected_baseline,
    "review yaml selects corrected_baseline");
  check(!config->pipeline.roi.enabled, "review yaml keeps ROI disabled");
  check(config->initialization.model_rules.empty(), "review yaml has no model rules");
  check(config->pipeline.geometry.catalog.definitions.empty(), "review yaml has no geometry");
  check(!config->samples.enabled, "review yaml keeps sampling disabled");

  // 该配置在"没有后端能力"的机器上必须仍然可启动（只检测），
  // 因为 ROI 关闭时不应要求裁剪能力。
  const auto issues = auto_aim::runtime::validate_runtime_config(
    *config, auto_aim::roi::BackendCapabilities{});
  check(
    !has_issue(issues, "predictive_roi.enabled"),
    "review yaml with ROI disabled must start without backend crop capability");

  // 但把它改成 upstream 仍然合法（ROI 关闭）。
  PipelineConfig upstream = config->pipeline;
  upstream.profile = ExecutionProfile::upstream_reference;
  check(
    !has_issue(
      auto_aim::roi::validate_pipeline_config(upstream, auto_aim::roi::BackendCapabilities{}),
      "pipeline.profile"),
    "upstream with ROI disabled must be legal");
}

// =========================================================================
// 15. 缺文件必须抛出而非返回默认配置
// =========================================================================
void test_missing_file_throws()
{
  std::string message;
  check(
    throws(
      [] { auto_aim::roi::load_config("/definitely/not/a/real/path.yaml"); }, &message),
    "loading a missing file must throw, not return defaults");
  check(!message.empty(), "error message must not be empty");
}

}  // namespace

int main()
{
  test_valid_config_parses();
  test_upstream_plus_roi_rejected();
  test_unsupported_backend_rejected_not_downgraded();
  test_missing_thresholds_detected();
  test_duplicate_keys_rejected();
  test_unknown_enum_rejected();
  test_out_of_range_rejected();
  test_g4_request_rejected();
  test_geometry_evidence_not_upgraded();
  test_sample_limits();
  test_runtime_config();
  test_timing_offset_requires_evidence();
  test_initialization_rules_require_evidence();
  test_review_yaml_loads();
  test_missing_file_throws();

  std::printf("m00_config_loader: %d checks, %d failures\n", g_checks, g_failures);
  return g_failures == 0 ? 0 : 1;
}
