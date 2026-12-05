// M00 配置契约测试（bootstrap / P0）
//
// 目的：在 M00 尚未实现 load_*/validate_* 之前，先把「配置层必须满足的规则」
// 用可执行断言固定下来，作为后续实现的验收基线（D-7 / D-7b）。
//
// 本测试只验证数据类型层面的契约与判定逻辑的可表达性：
//   - 配置合法性（启动期）与本帧资格（逐帧）必须分离；
//   - 默认关闭、缺项不猜、不支持即拒绝；
//   - upstream + ROI=true 属非法组合。
//
// 这里不调用任何尚未定义的 load_/validate_ 符号（那会链接失败），
// 而是用框架自带的枚举/结构表达规则，证明规则本身自洽。

#include <cstdio>
#include <optional>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

#include "tasks/auto_aim/core/frame.hpp"
#include "tasks/auto_aim/core/geometry.hpp"
#include "tasks/auto_aim/roi/config.hpp"
#include "tasks/auto_aim/roi/network.hpp"
#include "tasks/auto_aim/roi/pipeline.hpp"
#include "tasks/auto_aim/roi/scheduler.hpp"
#include "tasks/auto_aim/roi/types.hpp"
#include "tasks/auto_aim/observation/association.hpp"
#include "tasks/auto_aim/observation/initialization.hpp"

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

using auto_aim::core::ExecutionProfile;
using auto_aim::roi::BackendCapabilities;
using auto_aim::roi::ConfigIssue;
using auto_aim::roi::DetectionMode;
using auto_aim::roi::PipelineConfig;
using auto_aim::roi::RoiConfig;

// ---------------------------------------------------------------------------
// 规则 R1：upstream_reference + ROI=true 必须被判定为非法组合。
// 这是 g3_baseline_profile_regression 的负例，也是 CONTRACT_DECISIONS D-7 的核心。
// 该规则不依赖任何算法实现，因此 bootstrap 阶段即可验。
// ---------------------------------------------------------------------------
bool is_illegal_profile_roi_combination(const PipelineConfig & config)
{
  return config.profile == ExecutionProfile::upstream_reference && config.roi.enabled;
}

void test_upstream_with_roi_is_rejected()
{
  PipelineConfig config{};
  // 默认：upstream + ROI 关闭 => 合法（这就是 U 路径）。
  check(
    !is_illegal_profile_roi_combination(config),
    "default config (upstream, roi disabled) must be legal");

  config.roi.enabled = true;
  check(
    is_illegal_profile_roi_combination(config),
    "upstream_reference + roi.enabled must be rejected at startup");

  // corrected 基线允许 ROI，但仍受后端能力约束（见 R2）。
  config.profile = ExecutionProfile::corrected_baseline;
  check(
    !is_illegal_profile_roi_combination(config),
    "corrected_baseline + roi.enabled must not be rejected by this rule");
}

// ---------------------------------------------------------------------------
// 规则 R2：ROI 启用时后端必须真正支持上下文裁剪和 640×640，
// 否则必须拒绝，而不是静默退回全图（契约 12 / D-7）。
// ---------------------------------------------------------------------------
bool backend_supports_roi(const BackendCapabilities & caps)
{
  return caps.contextual_crop_supported && caps.network_size.width == 640 &&
         caps.network_size.height == 640;
}

bool should_reject_for_backend(const PipelineConfig & config, const BackendCapabilities & caps)
{
  return config.roi.enabled && !backend_supports_roi(caps);
}

void test_unsupported_backend_is_rejected_not_downgraded()
{
  BackendCapabilities caps{};
  check(!backend_supports_roi(caps), "default BackendCapabilities must not claim ROI support");

  PipelineConfig config{};
  config.profile = ExecutionProfile::corrected_baseline;
  config.roi.enabled = true;

  // 后端不支持时必须拒绝。
  check(
    should_reject_for_backend(config, caps),
    "roi enabled with unsupported backend must be rejected, not silently downgraded");

  caps.contextual_crop_supported = true;
  caps.network_size = {640, 640};
  check(!should_reject_for_backend(config, caps), "a fully capable backend must be accepted");

  // 尺寸不符也必须拒绝：G3 固定 640（契约 6）。
  caps.network_size = {320, 320};
  check(
    should_reject_for_backend(config, caps),
    "non-640 network size must be rejected for G3 even if crop is supported");

  // ROI 关闭时不因后端能力拒绝（U/C 全图路径）。
  config.roi.enabled = false;
  caps.contextual_crop_supported = false;
  caps.network_size = {0, 0};
  check(
    !should_reject_for_backend(config, caps),
    "roi disabled must not be gated on backend ROI capability");
}

// ---------------------------------------------------------------------------
// 规则 R3：ROI 启用时，所有运行阈值必须显式给出。
// 缺失即启动失败，不允许用"看似保守"的默认值激活（契约 2、5、13）。
// ---------------------------------------------------------------------------
bool roi_thresholds_complete(const RoiConfig & roi)
{
  return roi.max_prior_age.has_value() && roi.max_prediction_dt.has_value() &&
         roi.recover_after_miss.has_value() && roi.global_search_interval.has_value() &&
         roi.padding_ratio.has_value() && roi.min_padding_px.has_value() &&
         roi.min_crop_size.has_value() && roi.max_crop_area_ratio.has_value() &&
         roi.min_camera_depth_m.has_value() && roi.miss_expansion_px_per_second.has_value();
}

void test_roi_thresholds_must_be_explicit()
{
  RoiConfig roi{};
  // 禁用时允许为空。
  check(!roi_thresholds_complete(roi), "disabled roi may omit thresholds");

  roi.max_prior_age = auto_aim::core::Seconds{0.08};
  check(!roi_thresholds_complete(roi), "partially specified roi must still be incomplete");

  roi.max_prediction_dt = auto_aim::core::Seconds{0.08};
  roi.recover_after_miss = auto_aim::core::Seconds{0.04};
  roi.global_search_interval = auto_aim::core::Seconds{0.25};
  roi.padding_ratio = 1.5;
  roi.min_padding_px = 32;
  roi.min_crop_size = auto_aim::core::ImageSize{64, 64};
  roi.max_crop_area_ratio = 0.85;
  roi.min_camera_depth_m = 0.05;
  roi.miss_expansion_px_per_second = 800.0;
  check(roi_thresholds_complete(roi), "fully specified roi thresholds must be complete");
}

// ---------------------------------------------------------------------------
// 规则 R4：采样配置启用时必须同时给出四项上限，否则无界写盘（契约 14）。
// ---------------------------------------------------------------------------
bool sample_limits_complete(const auto_aim::roi::SampleConfig & sample)
{
  return sample.max_total_bytes > 0 && sample.max_events > 0 && sample.max_buffer_bytes > 0 &&
         sample.max_buffer_frames > 0;
}

void test_sample_limits_required_when_enabled()
{
  auto_aim::roi::SampleConfig sample{};
  check(!sample_limits_complete(sample), "default sample config has no limits");
  check(!sample.enabled, "sampling must default to disabled");

  sample.enabled = true;
  check(
    !sample_limits_complete(sample),
    "enabling sampling without limits must be detectable as invalid");

  sample.max_total_bytes = 1u << 30;
  sample.max_events = 200;
  sample.max_buffer_bytes = 64u << 20;
  sample.max_buffer_frames = 128;
  check(sample_limits_complete(sample), "sampling with all four limits must be valid");
}

// ---------------------------------------------------------------------------
// 规则 R5：几何证据不得被配置"升级"。unconfirmed 只能保持 unconfirmed。
// ---------------------------------------------------------------------------
void test_geometry_evidence_not_upgraded_by_config()
{
  using auto_aim::core::GeometryContext;
  using auto_aim::core::GeometryEvidence;
  using auto_aim::core::GeometryPolicy;
  using auto_aim::core::GeometryUse;
  using auto_aim::core::ArmorGeometry;

  GeometryContext context{};
  check(
    context.policy == GeometryPolicy::require_confirmed,
    "default geometry policy must be require_confirmed");
  check(
    context.use == GeometryUse::deployment,
    "default geometry use must be deployment, not legacy experiment");

  // 空目录：允许检测采样，但不提供 PnP/ROI 资格。
  check(
    context.catalog.definitions.empty(),
    "default catalog must be empty (no fabricated new-season geometry)");

  ArmorGeometry geometry{};
  check(
    geometry.evidence == GeometryEvidence::unconfirmed,
    "fresh ArmorGeometry must be unconfirmed");
  // 没有任何枚举值可以把 unconfirmed 变成 confirmed 而不显式赋值。
  check(geometry.evidence != GeometryEvidence::confirmed, "unconfirmed must not equal confirmed");
  check(
    geometry.evidence != GeometryEvidence::legacy_reference,
    "unconfirmed must not equal legacy_reference");
}

// ---------------------------------------------------------------------------
// 规则 R6：AssociationConfig 的 NIS 阈值默认必须为空（不得沿用 0.711 之类旧值）。
// ---------------------------------------------------------------------------
void test_association_defaults_have_no_magic_thresholds()
{
  auto_aim::observation::AssociationConfig config{};
  check(!config.nis_upper_probability.has_value(), "NIS upper probability must default to empty");
  check(
    !config.max_reprojection_error_px.has_value(),
    "max reprojection error must default to empty");
  check(!config.min_camera_depth_m.has_value(), "min camera depth must default to empty");
  check(!config.max_observation_age.has_value(), "max observation age must default to empty");
  check(config.retain_class_evidence, "class evidence must be retained by default");
  check(
    config.class_compatibility_policy_key.empty(),
    "class compatibility policy must not default to a guessed key");
}

// ---------------------------------------------------------------------------
// 规则 R7：初始化规则默认必须为空——未知新装甲不得靠旧常数补齐（契约 2）。
// ---------------------------------------------------------------------------
void test_initialization_defaults_empty()
{
  auto_aim::observation::InitializationConfig config{};
  check(
    config.model_rules.empty(),
    "no initialization model rule may be provided by default (unknown new armor)");
  // 启动期校验入口必须以「配置 -> 问题列表」的纯函数形式存在（不修改输入、不写盘）。
  // 注意：此处只用 decltype 校验签名，不 ODR-use 该符号——它目前仅声明、尚无定义，
  // 一旦在测试里调用就会变成真实的链接错误（见 CONTRACT_DECISIONS 0. 的事实基线）。
  static_assert(
    std::is_same<
      decltype(auto_aim::observation::validate_initialization_config(
        std::declval<const auto_aim::observation::InitializationConfig &>())),
      std::vector<std::string>>::value,
    "validate_initialization_config must return std::vector<std::string> for a const config");
}

// ---------------------------------------------------------------------------
// 规则 R8：检测计划必须能把「ROI 关闭」表达为 roi_disabled 而不是 skip。
// 二者语义不同：前者是全图基线，后者是不处理该帧（契约 11）。
// ---------------------------------------------------------------------------
void test_reason_distinguishes_roi_disabled_from_skip()
{
  using auto_aim::roi::Reason;
  check(
    static_cast<int>(Reason::roi_disabled) != static_cast<int>(Reason::none),
    "roi_disabled must be distinguishable from none");
  check(
    static_cast<int>(Reason::unsupported_backend) != static_cast<int>(Reason::none),
    "unsupported_backend must be a distinct reason");
  check(
    static_cast<int>(Reason::geometry_unconfirmed) !=
      static_cast<int>(Reason::geometry_definition_mismatch),
    "geometry_unconfirmed and geometry_definition_mismatch must not collapse");
}

}  // namespace

int main()
{
  test_upstream_with_roi_is_rejected();
  test_unsupported_backend_is_rejected_not_downgraded();
  test_roi_thresholds_must_be_explicit();
  test_sample_limits_required_when_enabled();
  test_geometry_evidence_not_upgraded_by_config();
  test_association_defaults_have_no_magic_thresholds();
  test_initialization_defaults_empty();
  test_reason_distinguishes_roi_disabled_from_skip();

  std::printf("m00_config_contract: %d checks, %d failures\n", g_checks, g_failures);
  return g_failures == 0 ? 0 : 1;
}
