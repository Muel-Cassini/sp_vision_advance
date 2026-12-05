#include "replay.hpp"

#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

namespace auto_aim::evaluation
{
namespace
{
const char * to_string(ExperimentPath path)
{
  switch (path) {
    case ExperimentPath::upstream: return "upstream";
    case ExperimentPath::corrected_full: return "corrected_full";
    case ExperimentPath::corrected_roi: return "corrected_roi";
    case ExperimentPath::uncertainty_roi: return "uncertainty_roi";
    case ExperimentPath::scheduled_input: return "scheduled_input";
    case ExperimentPath::calibrated_noise: return "calibrated_noise";
  }
  return "unknown";
}

const char * to_string(ValidationDomain domain)
{
  switch (domain) {
    case ValidationDomain::synthetic: return "synthetic";
    case ValidationDomain::recorded_video: return "recorded_video";
    case ValidationDomain::target_hardware: return "target_hardware";
    case ValidationDomain::vehicle: return "vehicle";
  }
  return "unknown";
}

void append_escaped(std::string & out, const std::string & value)
{
  out.push_back('"');
  for (char c : value) {
    switch (c) {
      case '"': out += "\\\""; break;
      case '\\': out += "\\\\"; break;
      case '\n': out += "\\n"; break;
      case '\r': out += "\\r"; break;
      case '\t': out += "\\t"; break;
      default:
        if (static_cast<unsigned char>(c) < 0x20) {
          char buf[8];
          std::snprintf(buf, sizeof(buf), "\\u%04x", static_cast<unsigned int>(c));
          out += buf;
        } else {
          out.push_back(c);
        }
    }
  }
  out.push_back('"');
}

void append_string(std::string & out, const char * name, const std::string & value)
{
  out += '"';
  out += name;
  out += "\":";
  append_escaped(out, value);
}

void append_uint(std::string & out, const char * name, std::uint64_t value)
{
  out += '"';
  out += name;
  out += "\":";
  out += std::to_string(value);
}

// 指标没有证据时必须写 null。写 0 会被下游当成"测到了，值就是 0"。
void append_optional_double(std::string & out, const char * name, const std::optional<double> & value)
{
  out += '"';
  out += name;
  out += "\":";
  if (!value.has_value() || !std::isfinite(*value)) {
    out += "null";
  } else {
    char buf[32];
    std::snprintf(buf, sizeof(buf), "%.9g", *value);
    out += buf;
  }
}

// 是否是"真实采集"的域：只有这些域才允许出现延迟与硬件指标。
bool is_hardware_domain(ValidationDomain domain)
{
  return domain == ValidationDomain::target_hardware || domain == ValidationDomain::vehicle;
}

}  // namespace

struct ReplayRunner::State {};
ReplayRunner::ReplayRunner() : state_(std::make_unique<State>()) {}

ReplayRunner::~ReplayRunner() = default;

std::vector<std::string> validate_comparison(
  const ExperimentSpec & baseline, const ExperimentSpec & candidate)
{
  std::vector<std::string> issues;

  const bool baseline_is_corrected = baseline.path != ExperimentPath::upstream;
  const bool candidate_is_corrected = candidate.path != ExperimentPath::upstream;

  // ---- 1. 域必须相同；合成不能和实车"比较" ----
  if (baseline.domain != candidate.domain) {
    issues.push_back(
      std::string("comparison crosses validation domains (") + to_string(baseline.domain) +
      " vs " + to_string(candidate.domain) +
      "); synthetic, recorded, target-hardware and vehicle results must stay isolated");
  }

  // ---- 2. upstream 与 corrected 的公共资产必须一致 ----
  // 只有检测视图允许不同；其余一律锁定。
  struct Field
  {
    const char * name;
    const std::string & baseline_value;
    const std::string & candidate_value;
  };
  const Field fields[] = {
    {"weights_key", baseline.weights_key, candidate.weights_key},
    {"geometry_catalog_revision", baseline.geometry_catalog_revision,
     candidate.geometry_catalog_revision},
    {"calibration_key", baseline.calibration_key, candidate.calibration_key},
    {"time_mapping_key", baseline.time_mapping_key, candidate.time_mapping_key},
    {"localization_policy_key", baseline.localization_policy_key, candidate.localization_policy_key},
    {"noise_policy_key", baseline.noise_policy_key, candidate.noise_policy_key},
    {"association_policy_key", baseline.association_policy_key, candidate.association_policy_key},
    {"config_key", baseline.config_key, candidate.config_key},
    {"hardware_key", baseline.hardware_key, candidate.hardware_key},
    {"backend_key", baseline.backend_key, candidate.backend_key},
    {"model_variant_manifest_key", baseline.model_variant_manifest_key,
     candidate.model_variant_manifest_key},
  };

  for (const auto & field : fields) {
    if (field.baseline_value != field.candidate_value) {
      issues.push_back(
        std::string("comparison changes locked asset '") + field.name + "' (" +
        field.baseline_value + " vs " + field.candidate_value +
        "); C/R may differ only in the detection view");
    }
  }

  // ---- 3. 同一批录制/标注必须一致 ----
  if (baseline.recording_manifest != candidate.recording_manifest) {
    issues.push_back("comparison uses different recording manifests");
  }
  if (baseline.independent_annotations != candidate.independent_annotations) {
    issues.push_back("comparison uses different independent annotation sets");
  }
  if (baseline.session_keys != candidate.session_keys) {
    issues.push_back("comparison uses different session sets");
  }

  // ---- 4. 一条路径不能和自己比较 ----
  if (baseline.path == candidate.path) {
    issues.push_back(
      std::string("comparison compares path '") + to_string(baseline.path) + "' with itself");
  }

  const bool cr = (baseline.path == ExperimentPath::corrected_full && candidate.path == ExperimentPath::corrected_roi) ||
    (candidate.path == ExperimentPath::corrected_full && baseline.path == ExperimentPath::corrected_roi);
  if (baseline_is_corrected == candidate_is_corrected && baseline.path != candidate.path && !cr)
    issues.push_back("G4 requires exactly one factor declared in a supported comparison");

  return issues;
}

std::string serialize_report(const ExperimentReport & report)
{
  std::string out;
  out.reserve(1024);
  out += '{';

  out += "\"experiment\":{";
  append_string(out, "path", to_string(report.experiment.path));
  out += ',';
  append_string(out, "domain", to_string(report.experiment.domain));
  out += ',';
  append_string(out, "weights_key", report.experiment.weights_key);
  out += ',';
  append_string(out, "geometry_catalog_revision", report.experiment.geometry_catalog_revision);
  out += ',';
  append_string(out, "calibration_key", report.experiment.calibration_key);
  out += ',';
  append_string(out, "time_mapping_key", report.experiment.time_mapping_key);
  out += ',';
  append_string(out, "hardware_key", report.experiment.hardware_key);
  out += ',';
  append_string(out, "backend_key", report.experiment.backend_key);
  const std::pair<const char *, const std::string *> identity[] = {
    {"recording_manifest", &report.experiment.recording_manifest},
    {"independent_annotations", &report.experiment.independent_annotations},
    {"localization_policy_key", &report.experiment.localization_policy_key},
    {"noise_policy_key", &report.experiment.noise_policy_key},
    {"association_policy_key", &report.experiment.association_policy_key},
    {"config_key", &report.experiment.config_key},
    {"model_variant_manifest_key", &report.experiment.model_variant_manifest_key},
  };
  for (const auto & field : identity) {
    out += ',';
    append_string(out, field.first, *field.second);
  }
  out += ",\"session_keys\":[";
  for (std::size_t i = 0; i < report.experiment.session_keys.size(); ++i) {
    if (i) out += ',';
    append_escaped(out, report.experiment.session_keys[i]);
  }
  out += ']';
  out += "},";

  append_uint(out, "frames", report.frames);
  out += ',';
  append_uint(out, "rejected_frames", report.rejected_frames);
  out += ',';
  append_uint(out, "misses", report.misses);
  out += ',';
  append_uint(out, "reacquisitions", report.reacquisitions);
  out += ',';

  // ---- 代理指标：无标签也可以计算，但仍是代理，不是准确率 ----
  append_optional_double(
    out, "relative_full_detection_retention", report.relative_full_detection_retention);
  out += ',';
  append_optional_double(out, "first_acquisition_seconds", report.first_acquisition_seconds);
  out += ',';
  append_optional_double(out, "recovery_seconds", report.recovery_seconds);
  out += ',';

  // ---- 有标签才能报的指标 ----
  append_optional_double(out, "labeled_recall", report.labeled_recall);
  out += ',';
  append_optional_double(out, "keypoint_error_px", report.keypoint_error_px);
  out += ',';
  append_optional_double(out, "labeled_roi_coverage", report.labeled_roi_coverage);
  out += ',';

  // ---- 延迟：只有目标硬件/实车域才允许有值 ----
  const bool hardware = is_hardware_domain(report.experiment.domain);
  append_optional_double(out, "end_to_end_p50_ms", hardware ? report.end_to_end_p50_ms : std::nullopt);
  out += ',';
  append_optional_double(out, "end_to_end_p95_ms", hardware ? report.end_to_end_p95_ms : std::nullopt);
  out += ',';
  append_optional_double(out, "end_to_end_p99_ms", hardware ? report.end_to_end_p99_ms : std::nullopt);
  out += ',';
  append_optional_double(out, "switch_peak_ms", hardware ? report.switch_peak_ms : std::nullopt);
  out += ',';

  append_string(out, "evidence_key", report.evidence_key);
  out += '}';
  return out;
}

}  // namespace auto_aim::evaluation
