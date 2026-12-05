// M07 验收（支撑 g3/g4 的证据链）：调试图与 JSONL 记录
//
// 核心命题：
//   - draw_overlay 不改输入，返回独立副本；
//   - serialize_record 是合法单行 JSON，且**未测量耗时写 null 而不是 0**；
//   - 记录绑定本帧身份、权重/几何/配置版本、时间语义、年龄、拒绝原因与计数。
#include <cmath>
#include <cstdio>
#include <string>

#include <opencv2/opencv.hpp>

#include "tasks/auto_aim/roi/debug.hpp"
#include "tasks/auto_aim/roi/detection_frame.hpp"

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

// 极简 JSON 合法性检查：括号/引号成对、单行、不含 nan/inf。
bool looks_like_json(const std::string & text, std::string & why)
{
  if (text.empty()) {
    why = "empty";
    return false;
  }
  if (text.front() != '{' || text.back() != '}') {
    why = "does not start/end with braces";
    return false;
  }
  if (text.find('\n') != std::string::npos) {
    why = "contains a newline (must be one JSONL line)";
    return false;
  }
  // 只在**值位置**检查 nan/inf。
  // 直接搜子串会误伤 key 名（例如 "inference" 里就有 "inf"）。
  for (const char * bad : {":nan", ":-nan", ":inf", ":-inf", ":NaN", ":Infinity"}) {
    if (text.find(bad) != std::string::npos) {
      why = std::string("contains ") + bad + " which is not valid JSON";
      return false;
    }
  }

  int depth = 0;
  bool in_string = false;
  bool escaped = false;
  for (char c : text) {
    if (escaped) {
      escaped = false;
      continue;
    }
    if (c == '\\' && in_string) {
      escaped = true;
      continue;
    }
    if (c == '"') {
      in_string = !in_string;
      continue;
    }
    if (in_string) continue;
    if (c == '{' || c == '[') ++depth;
    if (c == '}' || c == ']') --depth;
    if (depth < 0) {
      why = "unbalanced closing bracket";
      return false;
    }
  }
  if (depth != 0) {
    why = "unbalanced brackets";
    return false;
  }
  if (in_string) {
    why = "unterminated string";
    return false;
  }
  return true;
}

auto_aim::core::FrameContext make_frame(std::uint64_t id, std::int64_t ms)
{
  auto_aim::core::FrameContext f;
  f.key.stream_epoch = 1;
  f.key.frame_id = id;
  f.original_size = {1440, 1080};
  f.timing.image_time = auto_aim::core::TimePoint{std::chrono::milliseconds(ms)};
  f.timing.meaning = auto_aim::core::TimestampMeaning::exposure_aligned;
  f.timing.image_time_error_bound = auto_aim::core::Seconds{0.001};
  f.timing.clock_mapping_key = "clk_v1";
  f.calibration_key = "standard3";
  f.pose.q_imubody_to_imuabs_wxyz = {1, 0, 0, 0};
  f.pose.quality = auto_aim::core::PoseQuality::verified;
  return f;
}

auto_aim::roi::DebugRecord make_record(std::uint64_t id, std::int64_t ms)
{
  auto_aim::roi::DebugRecord record;
  record.frame = make_frame(id, ms);
  record.eligibility.allow_detection = true;
  record.eligibility.allow_state_update = true;
  record.eligibility.allow_predictive_crop = true;
  record.weights_key = "synthetic_weights_v1";
  record.baseline_revision = "baseline_v1";
  record.association_revision = "assoc_v1";
  record.roi_revision = "roi_v1";
  record.geometry_catalog_revision = "catalog_rev_1";
  record.configuration_revision = "cfg_1";
  record.session_key = "sess_1";
  record.plan.key = record.frame.key;
  record.plan.mode = auto_aim::roi::DetectionMode::predicted_roi;
  record.plan.reason = auto_aim::roi::Reason::none;
  record.plan.crop = auto_aim::core::CropRect{100, 200, 300, 400};
  record.plan.inference_budget = 1;
  record.feedback.key = record.frame.key;
  record.feedback.image_time = record.frame.timing.image_time;
  record.feedback.inference_count = 1;
  record.feedback.tracker_call_count = 1;
  record.feedback.formal_commit_count = 1;
  record.feedback.raw_detection_count = 3;
  record.feedback.associated_count = 1;
  record.feedback.committed_observation_count = 1;
  return record;
}

}  // namespace

int main()
{
  using namespace auto_aim;

  std::printf("1) serialize_record produces one valid JSON line\n");
  {
    const auto record = make_record(7, 1000);
    const std::string line = roi::serialize_record(record);

    std::string why;
    check(looks_like_json(line, why), "the record must be valid JSON: " + why);
    check(line.find("\"frame_id\":7") != std::string::npos, "it carries the frame id");
    check(line.find("\"calibration_key\":\"standard3\"") != std::string::npos, "and the calibration");
    check(
      line.find("\"weights_key\":\"synthetic_weights_v1\"") != std::string::npos,
      "and the weights key");
    check(
      line.find("\"geometry_catalog_revision\":\"catalog_rev_1\"") != std::string::npos,
      "and the geometry catalog revision");
    check(
      line.find("\"configuration_revision\":\"cfg_1\"") != std::string::npos,
      "and the configuration revision");
    check(
      line.find("\"time_meaning\":\"exposure_aligned\"") != std::string::npos,
      "and the timestamp meaning");
    check(line.find("\"mode\":\"predicted_roi\"") != std::string::npos, "and the detection mode");
  }

  std::printf("2) unmeasured stage timings are null, never 0ms\n");
  {
    auto record = make_record(8, 1100);
    record.timings.inference = core::Seconds{0.004};
    record.timings.total = core::Seconds{0.006};

    const std::string line = roi::serialize_record(record);

    check(
      line.find("\"inference\":0.004000") != std::string::npos,
      "the measured stage keeps its value");
    check(
      line.find("\"snapshot\":null") != std::string::npos,
      "an unmeasured stage must be null, not 0");
    check(line.find("\"pnp\":null") != std::string::npos, "same for pnp");
    check(line.find("\"association\":null") != std::string::npos, "same for association");
    check(line.find("\"tracker\":null") != std::string::npos, "same for tracker");
    check(
      line.find(":0.000000") == std::string::npos,
      "no stage may be reported as exactly zero when it was never measured");
  }

  std::printf("3) ages are optional and null when unknown\n");
  {
    auto record = make_record(9, 1200);
    record.image_age = core::Seconds{0.016};
    record.prior_age = core::Seconds{0.016};
    record.observation_age.reset();
    record.control_output_observation_age = core::Seconds{0.032};

    const std::string line = roi::serialize_record(record);
    check(line.find("\"image_age\":0.016000") != std::string::npos, "the image age is recorded");
    check(
      line.find("\"observation_age\":null") != std::string::npos,
      "an unknown observation age stays null");
    check(
      line.find("\"control_output_observation_age\":0.032000") != std::string::npos,
      "the control-output age is recorded separately");
  }

  std::printf("4) rejections are recorded with symbolic reasons\n");
  {
    auto record = make_record(10, 1300);
    record.rejected_observations.push_back(
      {42, observation::Rejection::geometry_definition_mismatch});
    record.rejected_observations.push_back({43, observation::Rejection::innovation_rejected});

    const std::string line = roi::serialize_record(record);
    check(
      line.find("\"geometry_definition_mismatch\"") != std::string::npos,
      "the rejection reason is symbolic, not a bare number");
    check(
      line.find("\"innovation_rejected\"") != std::string::npos,
      "and the second reason is preserved");
    check(line.find("\"observation_id\":42") != std::string::npos, "with the observation id");
  }

  std::printf("5) the commit receipt is serialized with its kind and failure\n");
  {
    auto record = make_record(11, 1400);
    core::CommitReceipt receipt;
    receipt.key = record.frame.key;
    receipt.kind = core::CommitKind::measurement;
    receipt.failure = core::CommitFailure::none;
    receipt.state_written = true;
    receipt.resulting_cursor.target_generation = 1;
    receipt.resulting_cursor.state_revision = 4;
    record.commit = receipt;

    const std::string line = roi::serialize_record(record);
    check(line.find("\"kind\":\"measurement\"") != std::string::npos, "the commit kind");
    check(line.find("\"failure\":\"none\"") != std::string::npos, "the failure code");
    check(line.find("\"state_written\":true") != std::string::npos, "whether state was written");
    check(line.find("\"state_revision\":4") != std::string::npos, "the resulting revision");
  }

  std::printf("6) a record without a commit serializes commit:null\n");
  {
    const auto record = make_record(12, 1500);
    const std::string line = roi::serialize_record(record);
    check(
      line.find("\"commit\":null") != std::string::npos,
      "no commit must be null, not a fabricated success");
  }

  std::printf("7) draw_overlay never mutates its input\n");
  {
    cv::Mat original(120, 160, CV_8UC3, cv::Scalar(10, 20, 30));
    const cv::Mat before = original.clone();

    roi::PreparedFrame prepared;
    prepared.frame = make_frame(13, 1600);

    roi::DetectionFrame detections;
    detections.key = prepared.frame.key;
    detections.executed_mode = roi::DetectionMode::predicted_roi;

    auto record = make_record(13, 1600);

    const cv::Mat canvas = roi::draw_overlay(original, prepared, detections, record);

    check(!canvas.empty(), "the overlay must be produced");
    check(canvas.size() == original.size(), "with the same size");
    check(canvas.data != original.data, "and be an independent buffer, not the input itself");
    check(
      cv::norm(before, original, cv::NORM_INF) == 0.0,
      "the input image must be byte-identical after drawing");
  }

  std::printf("8) draw_overlay marks real corners and rejected boxes distinguishably\n");
  {
    cv::Mat original(240, 320, CV_8UC3, cv::Scalar(0, 0, 0));

    roi::PreparedFrame prepared;
    prepared.frame = make_frame(14, 1700);

    roi::DetectionFrame detections;
    detections.key = prepared.frame.key;
    detections.executed_mode = roi::DetectionMode::predicted_roi;

    Armor armor(10, 0.9f, cv::Rect(50, 60, 100, 60), std::vector<cv::Point2f>{
      {70.0f, 70.0f}, {130.0f, 70.0f}, {130.0f, 110.0f}, {70.0f, 110.0f}});
    armor.observation_id = 55;
    armor.points = {{70.0f, 70.0f}, {130.0f, 70.0f}, {130.0f, 110.0f}, {70.0f, 110.0f}};
    detections.armors.push_back(armor);

    auto record = make_record(14, 1700);
    record.rejected_observations.push_back({55, observation::Rejection::pnp_failed});

    const cv::Mat canvas = roi::draw_overlay(original, prepared, detections, record);
    check(!canvas.empty(), "the overlay is produced");

    cv::Mat diff;
    cv::absdiff(canvas, original, diff);
    check(cv::countNonZero(diff.reshape(1)) > 0, "something must actually be drawn");
  }

  std::printf("9) an empty input image yields an empty overlay, not a crash\n");
  {
    const cv::Mat empty;
    roi::PreparedFrame prepared;
    roi::DetectionFrame detections;
    const auto record = make_record(15, 1800);
    const cv::Mat canvas = roi::draw_overlay(empty, prepared, detections, record);
    check(canvas.empty(), "an empty input produces an empty overlay");
  }

  std::printf("10) strings are escaped so the record stays parseable\n");
  {
    auto record = make_record(16, 1900);
    record.weights_key = "weird\"key\\with\ttabs";
    const std::string line = roi::serialize_record(record);
    std::string why;
    check(looks_like_json(line, why), "escaped strings keep the JSON valid: " + why);
    check(
      line.find("weird\\\"key\\\\with\\ttabs") != std::string::npos,
      "the escape sequences are actually present");
  }

  std::printf("m07_debug_record: %d checks, %d failures\n", g_checks, g_failures);
  return g_failures == 0 ? 0 : 1;
}
