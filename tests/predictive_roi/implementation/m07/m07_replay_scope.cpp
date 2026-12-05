// M07 验收：g4_replay_isolation_and_metric_scope
//
// 核心命题：
//   - C/R 比较必须锁定公共资产，只允许检测视图不同；
//   - 合成/录像/目标硬件/实车四类报告互不混合；
//   - 无标签指标为 null，无目标硬件测量时 P50/P95/P99 与切档峰值为空；
//   - 未联调的回放不得伪装成"跑过了、结果为零"。
#include <cstdio>
#include <string>
#include <vector>

#include "tasks/auto_aim/evaluation/replay.hpp"

namespace
{
int g_checks = 0;
int g_failures = 0;

void check(bool ok, const std::string & what)
{
  ++g_checks;
  if (!ok) {
    ++g_failures;
    std::printf("FAIL %s\n", what.c_str());
  }
}

bool contains(const std::vector<std::string> & issues, const std::string & needle)
{
  for (const auto & issue : issues) {
    if (issue.find(needle) != std::string::npos) return true;
  }
  return false;
}

auto_aim::evaluation::ExperimentSpec baseline_spec()
{
  auto_aim::evaluation::ExperimentSpec spec;
  spec.path = auto_aim::evaluation::ExperimentPath::upstream;
  spec.domain = auto_aim::evaluation::ValidationDomain::recorded_video;
  spec.recording_manifest = "rec_manifest_v1";
  spec.independent_annotations = "labels_v1";
  spec.weights_key = "weights_v1";
  spec.geometry_catalog_revision = "catalog_v1";
  spec.calibration_key = "calib_v1";
  spec.time_mapping_key = "clock_v1";
  spec.localization_policy_key = "loc_v1";
  spec.noise_policy_key = "noise_v1";
  spec.association_policy_key = "assoc_v1";
  spec.config_key = "cfg_v1";
  spec.hardware_key = "hw_none";
  spec.backend_key = "openvino_2024_6_cpu";
  spec.model_variant_manifest_key = "";
  spec.session_keys = {"sess_train_a", "sess_val_a"};
  return spec;
}

}  // namespace

int main()
{
  using namespace auto_aim;
  using evaluation::ValidationDomain;

  std::printf("1) a valid C/R comparison reports no issues\n");
  {
    const auto baseline = baseline_spec();
    auto candidate = baseline_spec();
    candidate.path = evaluation::ExperimentPath::corrected_roi;

    const auto issues = evaluation::validate_comparison(baseline, candidate);
    check(issues.empty(), "only the detection view differs, so the comparison is valid");
  }

  std::printf("2) changing a locked asset is rejected\n");
  {
    struct Case
    {
      const char * name;
      void (*mutate)(evaluation::ExperimentSpec &);
    };

    const Case cases[] = {
      {"weights_key", [](evaluation::ExperimentSpec & s) { s.weights_key = "other_weights"; }},
      {"geometry_catalog_revision",
       [](evaluation::ExperimentSpec & s) { s.geometry_catalog_revision = "catalog_v2"; }},
      {"calibration_key", [](evaluation::ExperimentSpec & s) { s.calibration_key = "calib_v2"; }},
      {"time_mapping_key", [](evaluation::ExperimentSpec & s) { s.time_mapping_key = "clock_v2"; }},
      {"localization_policy_key",
       [](evaluation::ExperimentSpec & s) { s.localization_policy_key = "loc_v2"; }},
      {"noise_policy_key", [](evaluation::ExperimentSpec & s) { s.noise_policy_key = "noise_v2"; }},
      {"association_policy_key",
       [](evaluation::ExperimentSpec & s) { s.association_policy_key = "assoc_v2"; }},
      {"config_key", [](evaluation::ExperimentSpec & s) { s.config_key = "cfg_v2"; }},
      {"backend_key", [](evaluation::ExperimentSpec & s) { s.backend_key = "other_backend"; }},
    };

    for (const auto & c : cases) {
      const auto baseline = baseline_spec();
      auto candidate = baseline_spec();
      candidate.path = evaluation::ExperimentPath::corrected_roi;
      c.mutate(candidate);

      const auto issues = evaluation::validate_comparison(baseline, candidate);
      check(!issues.empty(), std::string("changing ") + c.name + " must be rejected");
      check(
        contains(issues, c.name), std::string("the message must name ") + c.name);
    }
  }

  std::printf("3) comparing across validation domains is rejected\n");
  {
    const auto baseline = baseline_spec();  // recorded_video
    auto candidate = baseline_spec();
    candidate.path = evaluation::ExperimentPath::corrected_roi;
    candidate.domain = ValidationDomain::target_hardware;

    const auto issues = evaluation::validate_comparison(baseline, candidate);
    check(!issues.empty(), "a synthetic-vs-hardware comparison must be rejected");
    check(contains(issues, "validation domains"), "and named as a domain crossing");
  }

  std::printf("4) comparing different recordings or labels is rejected\n");
  {
    {
      const auto baseline = baseline_spec();
      auto candidate = baseline_spec();
      candidate.path = evaluation::ExperimentPath::corrected_roi;
      candidate.recording_manifest = "rec_manifest_v2";
      const auto issues = evaluation::validate_comparison(baseline, candidate);
      check(contains(issues, "recording manifests"), "a different recording is rejected");
    }
    {
      const auto baseline = baseline_spec();
      auto candidate = baseline_spec();
      candidate.path = evaluation::ExperimentPath::corrected_roi;
      candidate.independent_annotations = "labels_v2";
      const auto issues = evaluation::validate_comparison(baseline, candidate);
      check(contains(issues, "annotation"), "a different label set is rejected");
    }
    {
      const auto baseline = baseline_spec();
      auto candidate = baseline_spec();
      candidate.path = evaluation::ExperimentPath::corrected_roi;
      candidate.session_keys = {"sess_train_a"};
      const auto issues = evaluation::validate_comparison(baseline, candidate);
      check(contains(issues, "session"), "a different session set is rejected");
    }
  }

  std::printf("5) a path compared with itself is rejected\n");
  {
    const auto baseline = baseline_spec();
    const auto candidate = baseline_spec();
    const auto issues = evaluation::validate_comparison(baseline, candidate);
    check(contains(issues, "with itself"), "self-comparison must be rejected");
  }

  std::printf("6) two corrected paths require an explicit single factor\n");
  {
    const auto baseline = baseline_spec();
    auto candidate = baseline_spec();
    candidate.path = evaluation::ExperimentPath::uncertainty_roi;

    auto baseline_corrected = baseline;
    baseline_corrected.path = evaluation::ExperimentPath::corrected_roi;

    const auto issues =
      evaluation::validate_comparison(baseline_corrected, candidate);
    check(
      contains(issues, "exactly one factor"),
      "comparing two corrected paths must demand a declared factor");
  }

  std::printf("7) corrected full/ROI is a declared single view factor\n");
  {
    auto baseline = baseline_spec(); baseline.path = evaluation::ExperimentPath::corrected_full;
    auto candidate = baseline; candidate.path = evaluation::ExperimentPath::corrected_roi;
    check(evaluation::validate_comparison(baseline, candidate).empty(),
      "locked C/R paths are accepted without an unconditional rejection");
  }

  std::printf("8) serialize_report emits null for metrics without evidence\n");
  {
    evaluation::ExperimentReport report;
    report.experiment = baseline_spec();
    report.frames = 0;
    report.evidence_key = "not_executed:P1_software_only";

    const std::string json = evaluation::serialize_report(report);
    check(json.find("\"labeled_recall\":null") != std::string::npos, "recall is null");
    check(json.find("\"end_to_end_p95_ms\":null") != std::string::npos, "P95 is null");
    check(json.find("\"switch_peak_ms\":null") != std::string::npos, "the switch peak is null");
    check(
      json.find("\"relative_full_detection_retention\":null") != std::string::npos,
      "the proxy metric is null too when unmeasured");
    check(
      json.find("\"domain\":\"recorded_video\"") != std::string::npos,
      "the domain is recorded so results cannot be silently mixed");
  }

  std::printf("9) hardware metrics are suppressed outside a hardware domain\n");
  {
    evaluation::ExperimentReport report;
    report.experiment = baseline_spec();  // recorded_video
    report.experiment.domain = ValidationDomain::synthetic;

    // 即使调用方硬塞了数值，序列化时也必须清空：
    // 合成/录像域不允许出现目标硬件延迟。
    report.end_to_end_p50_ms = 12.5;
    report.end_to_end_p95_ms = 30.0;
    report.end_to_end_p99_ms = 45.0;
    report.switch_peak_ms = 60.0;

    const std::string json = evaluation::serialize_report(report);
    check(json.find("12.5") == std::string::npos, "the fabricated P50 must not appear");
    check(json.find("\"end_to_end_p95_ms\":null") != std::string::npos, "P95 must be null");
    check(json.find("\"end_to_end_p99_ms\":null") != std::string::npos, "P99 must be null");
    check(json.find("\"switch_peak_ms\":null") != std::string::npos, "the switch peak must be null");
  }

  std::printf("10) a target-hardware report may carry measured latencies\n");
  {
    evaluation::ExperimentReport report;
    report.experiment = baseline_spec();
    report.experiment.domain = ValidationDomain::target_hardware;
    report.experiment.hardware_key = "rk3588_npu_v1";

    report.end_to_end_p50_ms = 12.5;
    report.end_to_end_p95_ms = 30.0;
    report.end_to_end_p99_ms = 45.0;
    report.switch_peak_ms = 60.0;

    const std::string json = evaluation::serialize_report(report);
    check(json.find("\"end_to_end_p95_ms\":30") != std::string::npos, "measured P95 is emitted");
    check(json.find("\"end_to_end_p99_ms\":45") != std::string::npos, "measured P99 is emitted");
    check(json.find("\"switch_peak_ms\":60") != std::string::npos, "measured peak is emitted");
  }

  // Real image-driven U/C/R replay is exercised by dec04_replay_runtime.

  std::printf("12) the report is single-line JSON with the experiment identity\n");
  {
    evaluation::ExperimentReport report;
    report.experiment = baseline_spec();
    report.evidence_key = "not_executed:P1_software_only";

    const std::string json = evaluation::serialize_report(report);
    check(!json.empty() && json.front() == '{' && json.back() == '}', "it is a JSON object");
    check(json.find('\n') == std::string::npos, "and fits on one line");
    check(json.find("\"path\":\"upstream\"") != std::string::npos, "the path is recorded");
    check(json.find("\"weights_key\":\"weights_v1\"") != std::string::npos, "the weights key too");
    check(json.find("\"association_policy_key\":\"assoc_v1\"") != std::string::npos &&
      json.find("\"session_keys\":[\"sess_train_a\",\"sess_val_a\"]") != std::string::npos &&
      json.find("\"recording_manifest\":\"rec_manifest_v1\"") != std::string::npos,
      "persist locked policy, recording and session identity for reproducible comparisons");
    check(
      json.find("\"evidence_key\":\"not_executed:P1_software_only\"") != std::string::npos,
      "and the evidence key");
  }

  std::printf("13) a route with hardware metrics but a synthetic domain is not comparable\n");
  {
    auto synthetic = baseline_spec();
    synthetic.domain = ValidationDomain::synthetic;
    synthetic.path = evaluation::ExperimentPath::corrected_roi;

    const auto hardware = baseline_spec();  // recorded_video

    const auto issues = evaluation::validate_comparison(hardware, synthetic);
    check(
      contains(issues, "validation domains"),
      "synthetic vs recorded must never be merged into one comparison");
  }

  std::printf("m07_replay_scope: %d checks, %d failures\n", g_checks, g_failures);
  return g_failures == 0 ? 0 : 1;
}
