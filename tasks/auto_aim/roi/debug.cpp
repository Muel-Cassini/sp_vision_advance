#include "debug.hpp"
#include <fcntl.h>
#include <unistd.h>
#include <cerrno>
#include <set>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <deque>
#include <filesystem>
#include <fstream>
#include <mutex>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/opencv.hpp>
#include <string>
#include <thread>
#include <vector>

#include "detection_frame.hpp"
#include "tasks/auto_aim/armor.hpp"
#include "tasks/auto_aim/observation/types.hpp"

namespace auto_aim::roi
{
namespace
{
// ---------------------------------------------------------------------------
// JSONL 序列化助手
//
// 只用标准库，不引入第三方 JSON 依赖：本模块是诊断路径，
// 输出格式的稳定性比"少写几行代码"更重要。
// ---------------------------------------------------------------------------

void append_escaped(std::string & out, const std::string & value)
{
  out.push_back('"');
  for (char c : value) {
    switch (c) {
      case '"': out += "\\\""; break;
      case '\\': out += "\\\\"; break;
      case '\b': out += "\\b"; break;
      case '\f': out += "\\f"; break;
      case '\n': out += "\\n"; break;
      case '\r': out += "\\r"; break;
      case '\t': out += "\\t"; break;
      default:
        if (static_cast<unsigned char>(c) < 0x20) {
          // 控制字符必须转义，否则不是合法 JSON。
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

// 未测量的耗时写 null，不写 0。这是本模块最重要的一条序列化规则。
void append_optional_seconds(std::string & out, const char * name, const std::optional<Seconds> & v)
{
  out += '"';
  out += name;
  out += "\":";
  if (!v.has_value() || !std::isfinite(v->count())) {
    out += "null";
  } else {
    // 微秒级精度足够，且避免默认 6 位有效数字丢失毫秒以下差异。
    char buf[32];
    std::snprintf(buf, sizeof(buf), "%.6f", v->count());
    out += buf;
  }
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

void append_bool(std::string & out, const char * name, bool value)
{
  out += '"';
  out += name;
  out += "\":";
  out += value ? "true" : "false";
}

const char * to_string(DetectionMode mode)
{
  switch (mode) {
    case DetectionMode::upstream_reference: return "upstream_reference";
    case DetectionMode::full_search: return "full_search";
    case DetectionMode::predicted_roi: return "predicted_roi";
    case DetectionMode::expanded_roi: return "expanded_roi";
    case DetectionMode::periodic_full: return "periodic_full";
    case DetectionMode::skip: return "skip";
  }
  return "unknown";
}

const char * to_string(Reason reason)
{
  switch (reason) {
    case Reason::none: return "none";
    case Reason::roi_disabled: return "roi_disabled";
    case Reason::upstream_profile: return "upstream_profile";
    case Reason::empty_image: return "empty_image";
    case Reason::duplicate_frame: return "duplicate_frame";
    case Reason::out_of_order_frame: return "out_of_order_frame";
    case Reason::no_snapshot: return "no_snapshot";
    case Reason::tracker_not_stable: return "tracker_not_stable";
    case Reason::invalid_target: return "invalid_target";
    case Reason::missing_observation_time: return "missing_observation_time";
    case Reason::negative_prediction_dt: return "negative_prediction_dt";
    case Reason::stale_prior: return "stale_prior";
    case Reason::state_diverged: return "state_diverged";
    case Reason::stale_pose: return "stale_pose";
    case Reason::pose_unavailable: return "pose_unavailable";
    case Reason::unverified_time_alignment: return "unverified_time_alignment";
    case Reason::calibration_mismatch: return "calibration_mismatch";
    case Reason::target_generation_changed: return "target_generation_changed";
    case Reason::invalid_projection: return "invalid_projection";
    case Reason::no_projectable_candidates: return "no_projectable_candidates";
    case Reason::invalid_roi: return "invalid_roi";
    case Reason::excessive_roi_area: return "excessive_roi_area";
    case Reason::sustained_miss: return "sustained_miss";
    case Reason::periodic_search_due: return "periodic_search_due";
    case Reason::unsupported_backend: return "unsupported_backend";
    case Reason::invalid_configuration: return "invalid_configuration";
    case Reason::frame_mismatch: return "frame_mismatch";
    case Reason::invalid_transform: return "invalid_transform";
    case Reason::invalid_detection_geometry: return "invalid_detection_geometry";
    case Reason::inconsistent_feedback: return "inconsistent_feedback";
    case Reason::stream_changed: return "stream_changed";
    case Reason::state_update_forbidden: return "state_update_forbidden";
    case Reason::geometry_unconfirmed: return "geometry_unconfirmed";
    case Reason::geometry_definition_mismatch: return "geometry_definition_mismatch";
    case Reason::missing_roi_support: return "missing_roi_support";
    case Reason::unsupported_refinement: return "unsupported_refinement";
  }
  return "unknown";
}

const char * to_string(core::TimestampMeaning meaning)
{
  switch (meaning) {
    case core::TimestampMeaning::unknown: return "unknown";
    case core::TimestampMeaning::host_sdk_return: return "host_sdk_return";
    case core::TimestampMeaning::exposure_aligned: return "exposure_aligned";
  }
  return "unknown";
}

const char * to_string(core::CommitKind kind)
{
  switch (kind) {
    case core::CommitKind::none: return "none";
    case core::CommitKind::initialization: return "initialization";
    case core::CommitKind::prediction_only: return "prediction_only";
    case core::CommitKind::measurement: return "measurement";
    case core::CommitKind::reset: return "reset";
  }
  return "unknown";
}

const char * to_string(core::CommitFailure failure)
{
  switch (failure) {
    case core::CommitFailure::none: return "none";
    case core::CommitFailure::duplicate_frame: return "duplicate_frame";
    case core::CommitFailure::stale_revision: return "stale_revision";
    case core::CommitFailure::generation_mismatch: return "generation_mismatch";
    case core::CommitFailure::frame_mismatch: return "frame_mismatch";
    case core::CommitFailure::time_mismatch: return "time_mismatch";
    case core::CommitFailure::geometry_mismatch: return "geometry_mismatch";
    case core::CommitFailure::calibration_mismatch: return "calibration_mismatch";
    case core::CommitFailure::invalid_candidate: return "invalid_candidate";
    case core::CommitFailure::repeated_observation: return "repeated_observation";
    case core::CommitFailure::numerical_failure: return "numerical_failure";
  }
  return "unknown";
}

// 拒绝原因是诊断里最常用的一条信息：必须给出符号名而不是数字。
const char * to_string(observation::Rejection rejection)
{
  switch (rejection) {
    case observation::Rejection::none: return "none";
    case observation::Rejection::frame_mismatch: return "frame_mismatch";
    case observation::Rejection::duplicate_id: return "duplicate_id";
    case observation::Rejection::invalid_geometry: return "invalid_geometry";
    case observation::Rejection::unresolved_class: return "unresolved_class";
    case observation::Rejection::pose_unavailable: return "pose_unavailable";
    case observation::Rejection::pnp_failed: return "pnp_failed";
    case observation::Rejection::negative_depth: return "negative_depth";
    case observation::Rejection::non_finite_pose: return "non_finite_pose";
    case observation::Rejection::reprojection_rejected: return "reprojection_rejected";
    case observation::Rejection::innovation_rejected: return "innovation_rejected";
    case observation::Rejection::unmatched: return "unmatched";
    case observation::Rejection::duplicate_model_index: return "duplicate_model_index";
    case observation::Rejection::stale_observation: return "stale_observation";
    case observation::Rejection::invalid_covariance: return "invalid_covariance";
    case observation::Rejection::generation_mismatch: return "generation_mismatch";
    case observation::Rejection::update_failed: return "update_failed";
    case observation::Rejection::geometry_unconfirmed: return "geometry_unconfirmed";
    case observation::Rejection::geometry_definition_mismatch:
      return "geometry_definition_mismatch";
    case observation::Rejection::unknown_point_correspondence: return "unknown_point_correspondence";
    case observation::Rejection::unsupported_refinement: return "unsupported_refinement";
  }
  return "unknown";
}

void append_frame_key(std::string & out, const core::FrameKey & key)
{
  out += "{\"stream_epoch\":";
  out += std::to_string(key.stream_epoch);
  out += ",\"frame_id\":";
  out += std::to_string(key.frame_id);
  out += '}';
}

// 像素坐标用 double 输出，保留亚像素定位信息。
void append_point(std::string & out, const PixelPoint & p)
{
  char buf[64];
  std::snprintf(buf, sizeof(buf), "[%.3f,%.3f]", p.x, p.y);
  out += buf;
}

void append_rect(std::string & out, const CropRect & r)
{
  out += "{\"x\":";
  out += std::to_string(r.x);
  out += ",\"y\":";
  out += std::to_string(r.y);
  out += ",\"width\":";
  out += std::to_string(r.width);
  out += ",\"height\":";
  out += std::to_string(r.height);
  out += '}';
}

// 只读地取装甲的四个角点；不足四点就画多少算多少，绝不补齐。
std::vector<cv::Point2f> armor_corners(const Armor & armor)
{
  std::vector<cv::Point2f> points;
  points.reserve(armor.points.size());
  for (const auto & p : armor.points) {
    if (std::isfinite(p.x) && std::isfinite(p.y)) points.push_back(p);
  }
  return points;
}

}  // namespace

cv::Mat draw_overlay(
  const cv::Mat & original_image, const PreparedFrame & prepared, const DetectionFrame & detections,
  const DebugRecord & record)
{
  // 输入只读：所有绘制都在独立副本上完成。
  cv::Mat canvas;
  if (original_image.empty()) return canvas;
  original_image.copyTo(canvas);

  const int thickness = 2;

  // ---- 1. 实际 ROI / 全图计划 ----
  if (record.plan.crop.has_value()) {
    const auto & crop = *record.plan.crop;
    cv::rectangle(
      canvas, cv::Rect(crop.x, crop.y, crop.width, crop.height), cv::Scalar(0, 255, 255),
      thickness);
    const std::string label = std::string("roi:") + to_string(record.plan.mode);
    cv::putText(
      canvas, label, cv::Point(crop.x + 4, std::max(crop.y - 6, 12)), cv::FONT_HERSHEY_SIMPLEX,
      0.5, cv::Scalar(0, 255, 255), 1);
  }

  // ---- 2. 候选固定支撑（预测点；明确区分于真实检测）----
  if (prepared.projection.key.frame_id == record.frame.key.frame_id) {
    for (const auto & armor : prepared.projection.candidates) {
      std::vector<cv::Point2f> points;
      points.reserve(armor.support_points.size());
      for (const auto & p : armor.support_points) {
        points.emplace_back(static_cast<float>(p.x), static_cast<float>(p.y));
      }
      if (points.size() >= 3) {
        const std::vector<std::vector<cv::Point>> contour{std::vector<cv::Point>(
          points.begin(), points.end())};
        // 虚线感的细线：预测支撑不是实测角点，视觉上必须能区分。
        cv::polylines(canvas, contour, true, cv::Scalar(255, 128, 0), 1);
      }
    }
  }

  // ---- 3. 真实检测角点（独立颜色，最粗）----
  for (const auto & armor : detections.armors) {
    const auto points = armor_corners(armor);
    if (points.size() >= 3) {
      const std::vector<std::vector<cv::Point>> contour{std::vector<cv::Point>(
        points.begin(), points.end())};
      cv::polylines(canvas, contour, true, cv::Scalar(0, 255, 0), thickness);
    }
    for (const auto & p : points) {
      cv::circle(canvas, p, 3, cv::Scalar(0, 255, 0), -1);
    }
  }

  // ---- 4. 拒绝观测：画在**检测框**上并标注原因 ----
  // 拒绝的观测没有可靠角点，只能画框；颜色用红以示失败。
  for (const auto & rejected : record.rejected_observations) {
    for (const auto & armor : detections.armors) {
      if (!armor.observation_id.has_value()) continue;
      if (*armor.observation_id != rejected.observation_id) continue;
      cv::rectangle(canvas, armor.box, cv::Scalar(0, 0, 255), thickness);
      cv::putText(
        canvas, to_string(rejected.reason),
        cv::Point(armor.box.x, std::max(armor.box.y - 4, 10)), cv::FONT_HERSHEY_SIMPLEX, 0.4,
        cv::Scalar(0, 0, 255), 1);
    }
  }

  // ---- 5. 角标：帧号、模式、原因 ----
  {
    char header[160];
    std::snprintf(
      header, sizeof(header), "f%llu %s/%s",
      static_cast<unsigned long long>(record.frame.key.frame_id), to_string(record.plan.mode),
      to_string(record.plan.reason));
    cv::putText(
      canvas, header, cv::Point(6, 20), cv::FONT_HERSHEY_SIMPLEX, 0.55, cv::Scalar(255, 255, 255),
      2);
    cv::putText(
      canvas, header, cv::Point(6, 20), cv::FONT_HERSHEY_SIMPLEX, 0.55, cv::Scalar(0, 0, 0), 1);
  }

  return canvas;
}

std::string serialize_record(const DebugRecord & record)
{
  std::string out;
  out.reserve(1024);

  out += '{';

  // ---- 帧身份 ----
  out += "\"frame\":";
  append_frame_key(out, record.frame.key);
  out += ',';
  append_string(out, "calibration_key", record.frame.calibration_key);
  out += ',';
  append_string(out, "time_meaning", to_string(record.frame.timing.meaning));
  out += ',';
  // 时间来源必须是"这个时刻是什么含义"，不是把 SDK 返回时刻当曝光时刻。
  append_bool(out, "time_error_bound_known", record.frame.timing.image_time_error_bound.has_value());
  out += ',';
  append_string(out, "clock_mapping_key", record.frame.timing.clock_mapping_key);
  out += ',';

  // ---- 资格 ----
  out += "\"eligibility\":{";
  append_bool(out, "allow_detection", record.eligibility.allow_detection);
  out += ',';
  append_bool(out, "allow_state_update", record.eligibility.allow_state_update);
  out += ',';
  append_bool(out, "allow_predictive_crop", record.eligibility.allow_predictive_crop);
  out += "},";

  // ---- 计划与原因 ----
  append_string(out, "mode", to_string(record.plan.mode));
  out += ',';
  append_string(out, "reason", to_string(record.plan.reason));
  out += ',';
  append_string(out, "profile", record.plan.profile == ExecutionProfile::corrected_baseline
                                  ? "corrected_baseline"
                                  : "upstream_reference");
  out += ',';
  out += "\"crop\":";
  if (record.plan.crop.has_value()) {
    append_rect(out, *record.plan.crop);
  } else {
    out += "null";
  }
  out += ',';
  append_uint(out, "inference_budget", record.plan.inference_budget);
  out += ',';

  // ---- 版本绑定：没有这些就无法复现任何结论 ----
  append_string(out, "weights_key", record.weights_key);
  out += ',';
  append_string(out, "baseline_revision", record.baseline_revision);
  out += ',';
  append_string(out, "association_revision", record.association_revision);
  out += ',';
  append_string(out, "roi_revision", record.roi_revision);
  out += ',';
  append_string(out, "geometry_catalog_revision", record.geometry_catalog_revision);
  out += ',';
  append_string(out, "configuration_revision", record.configuration_revision);
  out += ',';
  append_string(out, "session_key", record.session_key);
  out += ',';

  // ---- 年龄（未测量留 null）----
  append_optional_seconds(out, "image_age", record.image_age);
  out += ',';
  append_optional_seconds(out, "prior_age", record.prior_age);
  out += ',';
  append_optional_seconds(out, "observation_age", record.observation_age);
  out += ',';
  append_optional_seconds(
    out, "control_output_observation_age", record.control_output_observation_age);
  out += ',';
  append_optional_seconds(out, "input_switch_time", record.input_switch_time);
  out += ',';

  // ---- 执行反馈计数 ----
  out += "\"feedback\":{";
  append_uint(out, "inference_count", record.feedback.inference_count);
  out += ',';
  append_uint(out, "tracker_call_count", record.feedback.tracker_call_count);
  out += ',';
  append_uint(out, "formal_prediction_count", record.feedback.formal_prediction_count);
  out += ',';
  append_uint(out, "formal_commit_count", record.feedback.formal_commit_count);
  out += ',';
  append_uint(out, "initialization_count", record.feedback.initialization_count);
  out += ',';
  append_uint(out, "reset_count", record.feedback.reset_count);
  out += ',';
  append_uint(out, "localizer_inference_count", record.feedback.localizer_inference_count);
  out += ',';
  append_uint(out, "scheduler_issue", static_cast<unsigned int>(record.feedback.scheduler_issue));
  out += ',';
  append_uint(out, "raw_detection_count", record.feedback.raw_detection_count);
  out += ',';
  append_uint(out, "associated_count", record.feedback.associated_count);
  out += ',';
  append_uint(out, "committed_observation_count", record.feedback.committed_observation_count);
  out += "},";

  // ---- 正式提交 ----
  out += "\"commit\":";
  if (record.commit.has_value()) {
    out += '{';
    append_string(out, "kind", to_string(record.commit->kind));
    out += ',';
    append_string(out, "failure", to_string(record.commit->failure));
    out += ',';
    append_bool(out, "state_written", record.commit->state_written);
    out += ',';
    out += "\"resulting_cursor\":{";
    append_uint(out, "target_generation", record.commit->resulting_cursor.target_generation);
    out += ',';
    append_uint(out, "state_revision", record.commit->resulting_cursor.state_revision);
    out += "}";
    out += '}';
  } else {
    out += "null";
  }
  out += ',';

  // ---- 几何解析：每条都带来源与拒绝原因 ----
  out += "\"geometry_resolutions\":[";
  for (std::size_t i = 0; i < record.geometry_resolutions.size(); ++i) {
    if (i != 0) out += ',';
    const auto & resolution = record.geometry_resolutions[i];
    out += '{';
    append_uint(out, "observation_id", resolution.observation_id);
    out += ',';
    append_bool(out, "resolved", resolution.geometry.has_value());
    out += ',';
    append_bool(out, "allow_pnp", resolution.readiness.allow_pnp);
    out += ',';
    append_bool(
      out, "allow_predictive_projection", resolution.readiness.allow_predictive_projection);
    out += ',';
    append_string(out, "reason", to_string(resolution.reason));
    out += ',';
    append_string(
      out, "definition_key",
      resolution.geometry.has_value() ? resolution.geometry->definition_key : std::string{});
    out += '}';
  }
  out += "],";

  // Persist the asset actually used by gating/posterior, not merely the
  // configured enable flag. Matrix values allow replay to audit the decision.
  out += "\"noise_decisions\":[";
  for (std::size_t i = 0; i < record.noise_decisions.size(); ++i) {
    if (i != 0) out += ',';
    const auto & decision = record.noise_decisions[i];
    out += '{';
    append_bool(out, "used_calibration", decision.used_calibration);
    out += ',';
    append_string(out, "calibration_key", decision.calibration_key);
    out += ',';
    append_string(out, "fallback_reason", decision.fallback_reason);
    out += ",\"measurement_R\":[";
    for (std::size_t row = 0; row < 4; ++row) {
      if (row != 0) out += ',';
      out += '[';
      for (std::size_t column = 0; column < 4; ++column) {
        if (column != 0) out += ',';
        const double value = decision.measurement_R[row][column];
        char buffer[64];
        std::snprintf(buffer, sizeof(buffer), "%.17g", value);
        out += std::isfinite(value) ? buffer : "null";
      }
      out += ']';
    }
    out += "]}";
  }
  out += "],";

  // ---- 创新统计 ----
  out += "\"prior_innovations\":[";
  for (std::size_t i = 0; i < record.prior_innovations.size(); ++i) {
    if (i != 0) out += ',';
    const auto & stats = record.prior_innovations[i];
    out += '{';
    char buf[64];
    std::snprintf(buf, sizeof(buf), "%.9g", stats.nis);
    out += "\"nis\":";
    out += buf;
    out += ',';
    std::snprintf(buf, sizeof(buf), "%.9g", stats.upper_threshold);
    out += "\"upper_threshold\":";
    out += buf;
    out += ',';
    append_bool(out, "accepted", stats.accepted);
    out += '}';
  }
  out += "],";

  // ---- 拒绝观测 ----
  out += "\"rejected_observations\":[";
  for (std::size_t i = 0; i < record.rejected_observations.size(); ++i) {
    if (i != 0) out += ',';
    out += '{';
    append_uint(out, "observation_id", record.rejected_observations[i].observation_id);
    out += ',';
    append_string(out, "reason", to_string(record.rejected_observations[i].reason));
    out += '}';
  }
  out += "],";

  // ---- 阶段耗时：每个都是 optional，未执行就是 null ----
  out += "\"timings\":{";
  append_optional_seconds(out, "snapshot", record.timings.snapshot);
  out += ',';
  append_optional_seconds(out, "prediction_projection", record.timings.prediction_projection);
  out += ',';
  append_optional_seconds(out, "scheduling", record.timings.scheduling);
  out += ',';
  append_optional_seconds(out, "preprocessing", record.timings.preprocessing);
  out += ',';
  append_optional_seconds(out, "inference", record.timings.inference);
  out += ',';
  append_optional_seconds(out, "detection_total", record.timings.detection_total);
  out += ',';
  append_optional_seconds(out, "decoding_restore", record.timings.decoding_restore);
  out += ',';
  append_optional_seconds(out, "localization", record.timings.localization);
  out += ',';
  append_optional_seconds(out, "uncertainty_bounds", record.timings.uncertainty_bounds);
  out += ',';
  append_optional_seconds(out, "resolution_selection", record.timings.resolution_selection);
  out += ',';
  append_optional_seconds(out, "pnp", record.timings.pnp);
  out += ',';
  append_optional_seconds(out, "association", record.timings.association);
  out += ',';
  append_optional_seconds(out, "state_commit", record.timings.state_commit);
  out += ',';
  append_optional_seconds(out, "tracker", record.timings.tracker);
  out += ',';
  append_optional_seconds(out, "aimer_shooter", record.timings.aimer_shooter);
  out += ',';
  append_optional_seconds(out, "total", record.timings.total);
  out += '}';

  out += '}';
  return out;
}

// ===========================================================================
// SampleCollector：有界困难样本采集
//
// 设计约束（逐条对应验收）：
//   - 禁用时不建目录、不起线程、不分配缓存；
//   - 磁盘字节 / 事件数 / 内存字节 / 帧数**同时**有界；
//   - 预算耗尽、写盘失败、关闭都只记录 drop，绝不无限阻塞主帧；
//   - 样本默认 unannotated，预测结果不转真值。
// ===========================================================================

struct SampleCollector::State
{
  SampleConfig config;
  data::SessionMetadata session;
  bool enabled = false;

  // 有界内存缓存：只存"待写"的最近帧，超过 max_buffer_bytes/frames 就丢最旧的。
  struct BufferedFrame
  {
    cv::Mat image;
    FrameKey key;
    TimePoint time;
    std::string metadata;
    std::uint64_t bytes = 0, event = 0;
  };
  std::deque<BufferedFrame> buffer, history;
  mutable std::mutex mutex;
  SampleStatistics stats;
  std::uint64_t disk_bytes = 0, next_event = 1;
  std::set<std::uint64_t> reserved_events, saved_event_ids;
  std::optional<TimePoint> last_event_time, post_until;
  std::uint64_t active_event = 0;

};

namespace
{
// 哪些情形值得留样：漏检、低分、类别冲突、位姿被拒、失锁、重新捕获、周期全图。
std::vector<data::SampleTrigger> classify_triggers(
  const DetectionFrame & detections, const DebugRecord & record, const SampleConfig & config)
{
  std::vector<data::SampleTrigger> triggers;

  if (detections.armors.empty() && detections.executed_mode != DetectionMode::skip) {
    triggers.push_back(data::SampleTrigger::miss);
  }
  if (detections.reason == Reason::sustained_miss) {
    triggers.push_back(data::SampleTrigger::lost);
  }
  if (detections.reason == Reason::periodic_search_due) {
    triggers.push_back(data::SampleTrigger::periodic_full);
  }
  if (detections.executed_mode == DetectionMode::full_search &&
      detections.reason == Reason::sustained_miss) {
    triggers.push_back(data::SampleTrigger::reacquired);
  }

  if (detections.executed_mode == DetectionMode::skip && detections.reason != Reason::none)
    triggers.push_back(data::SampleTrigger::rejected_pose);
  // 被拒绝的观测本身就是最难的样本。
  for (const auto & rejected : record.rejected_observations) {
    if (rejected.reason == observation::Rejection::unresolved_class ||
        rejected.reason == observation::Rejection::geometry_unconfirmed ||
        rejected.reason == observation::Rejection::geometry_definition_mismatch) {
      triggers.push_back(data::SampleTrigger::class_conflict);
    } else if (
      rejected.reason == observation::Rejection::pnp_failed ||
      rejected.reason == observation::Rejection::negative_depth ||
      rejected.reason == observation::Rejection::non_finite_pose ||
      rejected.reason == observation::Rejection::reprojection_rejected ||
      rejected.reason == observation::Rejection::innovation_rejected) {
      triggers.push_back(data::SampleTrigger::rejected_pose);
    }
  }

  // 低置信度：阈值必须来自配置，不能凭空定一个"看起来合理"的数。
  if (config.low_confidence_threshold.has_value()) {
    for (const auto & armor : detections.armors) {
      if (armor.confidence < *config.low_confidence_threshold) {
        triggers.push_back(data::SampleTrigger::low_score);
        break;
      }
    }
  }

  // 去重但保持顺序。
  std::vector<data::SampleTrigger> unique;
  for (auto trigger : triggers) {
    if (std::find(unique.begin(), unique.end(), trigger) == unique.end()) {
      unique.push_back(trigger);
    }
  }
  return unique;
}

std::string join_triggers(const std::vector<data::SampleTrigger> & triggers)
{
  std::string out;
  for (std::size_t i = 0; i < triggers.size(); ++i) {
    if (i != 0) out += '|';
    switch (triggers[i]) {
      case data::SampleTrigger::miss: out += "miss"; break;
      case data::SampleTrigger::low_score: out += "low_score"; break;
      case data::SampleTrigger::class_conflict: out += "class_conflict"; break;
      case data::SampleTrigger::rejected_pose: out += "rejected_pose"; break;
      case data::SampleTrigger::lost: out += "lost"; break;
      case data::SampleTrigger::reacquired: out += "reacquired"; break;
      case data::SampleTrigger::periodic_full: out += "periodic_full"; break;
    }
  }
  return out;
}

std::string hash_of(const cv::Mat & image)
{
  // FNV-1a over the raw buffer：只用于"内容是否相同"的追溯标识。
  std::uint64_t hash = 1469598103934665603ULL;
  const std::size_t total = image.total() * image.elemSize();
  const unsigned char * data = image.data;
  for (std::size_t i = 0; i < total; ++i) {
    hash ^= static_cast<std::uint64_t>(data[i]);
    hash *= 1099511628211ULL;
  }
  char buf[24];
  std::snprintf(buf, sizeof(buf), "%016llx", static_cast<unsigned long long>(hash));
  return buf;
}

std::string session_metadata_json(
  const data::SessionMetadata & session, const core::FrameKey & key,
  const std::vector<data::SampleTrigger> & triggers, const std::string & hash,
  const std::string & image_name, const DebugRecord & record)
{
  std::string out = "{";
  auto add_string = [&out](const char * name, const std::string & value) {
    out += '"';
    out += name;
    out += "\":";
    append_escaped(out, value);
  };
  add_string("session_key", session.session_key);
  out += ',';
  add_string("camera_key", session.camera_key);
  out += ',';
  add_string("geometry_evidence_key", session.geometry_evidence_key);
  out += ',';
  switch (session.split) {
    case data::DatasetSplit::unassigned: add_string("split", "unassigned"); break;
    case data::DatasetSplit::training: add_string("split", "training"); break;
    case data::DatasetSplit::validation: add_string("split", "validation"); break;
    case data::DatasetSplit::test: add_string("split", "test"); break;
  }
  out += ',';
  out += "\"frame\":";
  append_frame_key(out, key);
  out += ',';
  add_string("triggers", join_triggers(triggers));
  out += ',';
  add_string("original_image", image_name);
  out += ',';
  add_string("original_hash", hash);
  out += ',';
  // 采集器只写 unannotated；人工标注流程另行创建记录。
  add_string("annotation", "unannotated");
  out += ',';
  add_string("weights_key", record.weights_key);
  out += ',';
  add_string("geometry_catalog_revision", record.geometry_catalog_revision);
  out += ',';
  add_string("configuration_revision", record.configuration_revision);
  out += '}';
  return out;
}
}  // namespace

SampleCollector::SampleCollector(
  const SampleConfig & config, const data::SessionMetadata & session)
: state_(std::make_unique<State>())
{
  state_->config = config;
  state_->session = session;
  state_->enabled = config.enabled && config.max_total_bytes > 0 && config.max_events > 0 &&
    config.max_buffer_bytes > 0 && config.max_buffer_frames > 0;

  // 禁用时到此为止：不建目录、不起线程、不分配缓存。
  if (!state_->enabled) return;

  // 启用但会话元数据不完整 → 拒绝启用，而不是写出一批无法追溯的样本。
  if (session.session_key.empty() || std::filesystem::path(session.session_key).filename() != session.session_key ||
      session.session_key == "." || session.session_key == "..") {
    state_->enabled = false;
    return;
  }

  std::error_code error;
  std::filesystem::create_directories(config.output_directory, error);
  if (error) { state_->enabled = false; return; }
  // Restart accounting only recognizes complete samples owned by this collector.
  for (const auto & entry : std::filesystem::directory_iterator(config.output_directory)) {
    if (entry.path().extension() != ".json") continue;
    try {
      const auto meta = YAML::LoadFile(entry.path().string());
      if (meta["collector_format"].as<std::string>("") != "predictive_roi_samples_v2" ||
          meta["session_key"].as<std::string>("") != session.session_key) continue;
      const auto image_name = meta["original_image"].as<std::string>();
      if (std::filesystem::path(image_name).filename() != image_name) continue;
      const auto image = entry.path().parent_path() / image_name;
      if (!std::filesystem::is_regular_file(image)) continue;
      const auto id = meta["event_key"].as<std::uint64_t>();
      state_->saved_event_ids.insert(id);
      state_->reserved_events.insert(id);
      state_->next_event = std::max(state_->next_event, id + 1);
      state_->disk_bytes += entry.file_size() + std::filesystem::file_size(image);
    } catch (...) { /* Foreign or incomplete metadata is not ours. */ }
  }
  state_->stats.saved_events = state_->saved_event_ids.size();
  state_->stats.disk_bytes = state_->disk_bytes;
}

SampleCollector::~SampleCollector()
{
  // 析构时尽力把已缓存的事件 flush 掉，但不抛出、不阻塞。
  if (state_ && state_->enabled) {
    try {
      flush();
    } catch (...) {
      // 采集是诊断路径，析构期失败只能丢弃。
    }
  }
}

void SampleCollector::consider(
  const cv::Mat & image, const DetectionFrame & detections, const DebugRecord & record)
{
  if (!state_ || !state_->enabled || image.empty()) return;
  std::lock_guard<std::mutex> lock(state_->mutex);
  const auto now = record.frame.timing.image_time;
  const auto pre = state_->config.pre_event_duration.value_or(Seconds{0});
  while (!state_->history.empty() && now - state_->history.front().time > pre)
    state_->history.pop_front();
  const auto triggers = classify_triggers(detections, record, state_->config);
  bool append = state_->config.post_event_duration.value_or(Seconds{0}).count() > 0 &&
    state_->post_until && now <= *state_->post_until &&
    (!state_->last_event_time || now >= *state_->last_event_time);
  if (!append && !triggers.empty()) {
    const bool throttled = state_->last_event_time && state_->config.min_event_interval &&
      now - *state_->last_event_time < *state_->config.min_event_interval;
    if (!throttled && state_->reserved_events.size() < state_->config.max_events) {
      state_->active_event = state_->next_event++;
      state_->reserved_events.insert(state_->active_event); // reserve before buffering
      state_->last_event_time = now;
      state_->post_until = now + std::chrono::duration_cast<core::Clock::duration>(
        state_->config.post_event_duration.value_or(Seconds{0}));
      for (auto & previous : state_->history) {
        previous.event = state_->active_event;
        state_->buffer.push_back(std::move(previous));
      }
      state_->history.clear();
      append = true;
    } else ++state_->stats.dropped_events;
  }
  if (!append && pre.count() <= 0) return;
  State::BufferedFrame frame;
  frame.key = record.frame.key;
  frame.time = now;
  const std::string stem = state_->session.session_key + "_" +
    std::to_string(frame.key.stream_epoch) + "_" + std::to_string(frame.key.frame_id);
  frame.metadata = session_metadata_json(state_->session, frame.key, triggers,
    hash_of(image), stem + ".png", record);
  frame.metadata.pop_back();
  frame.metadata += ",\"collector_format\":\"predictive_roi_samples_v2\",\"debug\":" +
    serialize_record(record); // close the object only after assigning event ID at flush
  frame.bytes = image.total()*image.elemSize() + frame.metadata.size() + sizeof(frame);
  frame.event = state_->active_event;
  const auto refresh = [&]() {
    state_->stats.buffered_frames = state_->buffer.size() + state_->history.size();
    state_->stats.buffered_bytes = 0;
    for (const auto & f : state_->buffer) state_->stats.buffered_bytes += f.bytes;
    for (const auto & f : state_->history) state_->stats.buffered_bytes += f.bytes;
  };
  refresh();
  if (frame.bytes > state_->config.max_buffer_bytes) {
    ++state_->stats.dropped_frames; return; // never clone an oversized original
  }
  while (state_->stats.buffered_frames >= state_->config.max_buffer_frames ||
         state_->stats.buffered_bytes > state_->config.max_buffer_bytes - frame.bytes) {
    if (!state_->history.empty()) state_->history.pop_front();
    else if (!state_->buffer.empty()) state_->buffer.pop_front();
    else break;
    ++state_->stats.dropped_frames;
    refresh();
  }
  frame.image = image.clone();
  if (append) state_->buffer.push_back(std::move(frame));
  else state_->history.push_back(std::move(frame));
  refresh();
}

namespace
{
bool write_exclusive(const std::filesystem::path & path, const void * data, std::size_t size)
{
  int fd = ::open(path.c_str(), O_WRONLY | O_CREAT | O_EXCL, 0600);
  if (fd < 0) return false;
  const char * bytes = static_cast<const char *>(data);
  std::size_t offset = 0;
  while (offset < size) {
    const auto n = ::write(fd, bytes + offset, size - offset);
    if (n < 0 && errno == EINTR) continue;
    if (n <= 0) { ::close(fd); std::filesystem::remove(path); return false; }
    offset += static_cast<std::size_t>(n);
  }
  if (::close(fd) != 0) { std::filesystem::remove(path); return false; }
  return true;
}
}
void SampleCollector::flush()
{
  if (!state_ || !state_->enabled) return;
  // Explicit flush serializes disk budget reservation and writes, including
  // concurrent callers. process() only buffers; the owner chooses when to flush.
  std::lock_guard<std::mutex> lock(state_->mutex);
  while (!state_->buffer.empty()) {
    auto frame = std::move(state_->buffer.front());
    state_->buffer.pop_front();
    const std::string stem = state_->session.session_key + "_" +
      std::to_string(frame.key.stream_epoch) + "_" + std::to_string(frame.key.frame_id);
    const auto path = std::filesystem::path(state_->config.output_directory);
    const auto png = path / (stem + ".png"), json = path / (stem + ".json");
    std::vector<unsigned char> encoded;
    try {
      if (!cv::imencode(".png", frame.image, encoded)) throw std::runtime_error("encode");
      const std::string metadata = frame.metadata + ",\"event_key\":" + std::to_string(frame.event) + "}";
      const std::uint64_t size = encoded.size() + metadata.size();
      if (size > state_->config.max_total_bytes ||
          state_->disk_bytes > state_->config.max_total_bytes - size ||
          (!state_->saved_event_ids.count(frame.event) &&
           state_->saved_event_ids.size() >= state_->config.max_events)) {
        ++state_->stats.dropped_events; continue;
      }
      if (!write_exclusive(png, encoded.data(), encoded.size())) {
        ++state_->stats.dropped_events; continue;
      }
      if (!write_exclusive(json, metadata.data(), metadata.size())) {
        std::filesystem::remove(png); // only the image just created by us
        ++state_->stats.dropped_events; continue;
      }
      state_->disk_bytes += size;
      state_->saved_event_ids.insert(frame.event);
      state_->stats.saved_events = state_->saved_event_ids.size();
    } catch (...) { ++state_->stats.dropped_events; }
  }
  state_->stats.buffered_frames = state_->history.size();
  state_->stats.buffered_bytes = 0;
  for (const auto & f : state_->history) state_->stats.buffered_bytes += f.bytes;
  state_->stats.disk_bytes = state_->disk_bytes;
}

SampleStatistics SampleCollector::statistics() const
{
  if (!state_) return SampleStatistics{};
  std::lock_guard<std::mutex> lock(state_->mutex);
  SampleStatistics stats = state_->stats;
  stats.buffered_frames = state_->buffer.size() + state_->history.size();
  stats.disk_bytes = state_->disk_bytes;
  return stats;
}

}  // namespace auto_aim::roi
