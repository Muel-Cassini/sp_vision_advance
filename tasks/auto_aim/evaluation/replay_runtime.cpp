#include "replay.hpp"
#include <yaml-cpp/yaml.h>
#include <opencv2/imgcodecs.hpp>
#include <filesystem>
#include <set>
#include <stdexcept>
#include <cmath>
#include "tools/math_tools.hpp"
#include "tasks/auto_aim/runtime/frame_processor.hpp"
#include "tasks/auto_aim/aimer.hpp"
#include "tasks/auto_aim/shooter.hpp"
#include "tasks/auto_aim/tracker.hpp"
#include "tasks/auto_aim/solver.hpp"
#include "tasks/auto_aim/yolo.hpp"
#include "tasks/omniperception/decider.hpp"

namespace auto_aim::evaluation
{
ExperimentReport ReplayRunner::run(const ExperimentSpec & spec)
{
  if (spec.domain != ValidationDomain::synthetic && spec.domain != ValidationDomain::recorded_video)
    throw std::invalid_argument("offline replay cannot claim target hardware or vehicle measurements");
  const auto manifest = YAML::LoadFile(spec.recording_manifest);
  const auto directory = std::filesystem::absolute(spec.recording_manifest).parent_path();
  const auto resolve = [&](const std::string & value) {
    const std::filesystem::path path(value);
    return path.is_absolute() ? path.string() : (directory/path).string();
  };
  const auto domain = manifest["domain"].as<std::string>("");
  if (domain != "synthetic" && domain != "recorded_video")
    throw std::invalid_argument("replay manifest must explicitly declare synthetic or recorded_video");
  const bool synthetic = domain == "synthetic";
  if (synthetic != (spec.domain == ValidationDomain::synthetic))
    throw std::invalid_argument("replay manifest validation domain mismatch");
  if (!manifest["frames"].IsSequence()) throw std::invalid_argument("replay requires real frame entries");
  const auto config_path = resolve(manifest["config_path"].as<std::string>());
  // All stateful objects are created anew for EACH run, including repeated runs
  // on this same ReplayRunner. No Tracker/YOLO/scheduler/control history is shared.
  YOLO detector(config_path, false);
  Solver solver(config_path);
  Tracker tracker(config_path, solver);
  Aimer aimer(config_path);
  Shooter shooter(config_path);
  omniperception::Decider decider(config_path);
  auto config = std::make_shared<runtime::RuntimeConfig>(*runtime::load_runtime_config(config_path));
  config->pipeline.profile = spec.path == ExperimentPath::upstream
    ? core::ExecutionProfile::upstream_reference : core::ExecutionProfile::corrected_baseline;
  config->pipeline.roi.enabled = spec.path != ExperimentPath::upstream && spec.path != ExperimentPath::corrected_full;
  if (spec.path != ExperimentPath::upstream && spec.path != ExperimentPath::corrected_full &&
      spec.path != ExperimentPath::corrected_roi)
    throw std::invalid_argument("conditional replay factors require a separately declared supported comparison");
  const auto capabilities = detector.roi_capabilities();
  if ((!spec.weights_key.empty() && spec.weights_key != capabilities.definition.weights_key) ||
      (!spec.geometry_catalog_revision.empty() && spec.geometry_catalog_revision != config->pipeline.geometry.catalog.revision) ||
      (!spec.time_mapping_key.empty() && spec.time_mapping_key != config->timing.evidence_key))
    throw std::invalid_argument("replay asset binding differs from experiment specification");
  const auto issues = runtime::validate_runtime_config(*config, capabilities);
  if (!issues.empty()) throw std::invalid_argument(issues.front().message);
  runtime::FrameProcessor processor(detector, tracker, solver, decider, aimer, shooter);
  if (!processor.prepare_assets(*config).empty()) throw std::invalid_argument("replay asset preparation failed");
  ExperimentReport report;
  report.experiment = spec;
  std::set<std::pair<std::uint64_t,std::uint64_t>> seen;
  std::optional<core::TimePoint> started, missed_since;
  std::optional<core::TimePoint> last_time;
  std::optional<core::FrameKey> last_key;
  bool acquired = false;
  for (const auto & entry : manifest["frames"]) {
    ++report.frames;
    cv::Mat image = cv::imread(resolve(entry["image"].as<std::string>()));
    const core::TimePoint timestamp{std::chrono::nanoseconds(entry["sdk_return_ns"].as<std::int64_t>())};
    const core::FrameKey key{entry["stream_epoch"].as<std::uint64_t>(),entry["frame_id"].as<std::uint64_t>()};
    if (!started) started = timestamp;
    if (image.empty() || !seen.insert({key.stream_epoch,key.frame_id}).second) { ++report.rejected_frames; continue; }
    // U must obey the same input ordering checks as C/R; negative dt must never
    // reach its mutable legacy tracker. A restarted stream has a new epoch.
    if (last_time && (timestamp < *last_time ||
        (last_key->stream_epoch == key.stream_epoch && key.frame_id <= last_key->frame_id))) {
      ++report.rejected_frames; continue;
    }
    runtime::FrameRequest request;
    request.config = config;
    request.original_image = std::make_shared<const cv::Mat>(image);
    request.frame.key = key;
    request.frame.original_size = {image.cols,image.rows};
    request.frame.timing = core::make_frame_timing(timestamp, timestamp,
      core::TimestampMeaning::host_sdk_return, config->timing);
    request.frame.calibration_key = entry["calibration_key"].as<std::string>(spec.calibration_key);
    if (!spec.calibration_key.empty() && request.frame.calibration_key != spec.calibration_key)
      throw std::invalid_argument("frame calibration differs from locked replay specification");
    const auto qnode = entry["q_wxyz"];
    request.frame.pose.image_reference_time = request.frame.timing.image_time;
    if (!qnode.IsSequence() || qnode.size() != 4) { ++report.rejected_frames; continue; }
    {
      Eigen::Quaterniond q(qnode[0].as<double>(), qnode[1].as<double>(),
                           qnode[2].as<double>(), qnode[3].as<double>());
      if (!q.coeffs().allFinite() || !std::isfinite(q.squaredNorm()) || q.squaredNorm() <= 1e-6) {
        ++report.rejected_frames; continue;
      }
      q.normalize();
      request.frame.pose.q_imubody_to_imuabs_wxyz = {q.w(),q.x(),q.y(),q.z()};
      const auto query = core::make_imu_query(request.frame.timing, config->timing,
                                             core::TimePolicy::require_verified);
      // q_wxyz is recorded at image_time. Calibration errors are residuals;
      // a missing offset/bound cannot be upgraded by the presence of a quaternion.
      request.frame.pose.quality = core::PoseQuality::legacy_unverified;
      if (query && query->residual_time_error_bound && !config->timing.evidence_key.empty()) {
        request.frame.pose.quality = core::PoseQuality::verified;
        request.frame.pose.time_error_bound = query->residual_time_error_bound;
      }
    }
    last_time = timestamp; last_key = key;
    request.processing_time = request.frame.timing.image_time;
    request.control_environment.predict_to_now = false;
    request.control_environment.bullet_speed_m_s = manifest["bullet_speed"].as<double>(25.0);
    bool found = false;
    if (spec.path == ExperimentPath::upstream) {
      const auto & q = request.frame.pose.q_imubody_to_imuabs_wxyz;
      solver.set_R_gimbal2world(Eigen::Quaterniond(q[0],q[1],q[2],q[3]));
      auto armors = detector.detect(image);
      decider.armor_filter(armors); decider.set_priority(armors);
      auto targets = tracker.track(armors, request.frame.timing.image_time);
      const auto command = aimer.aim_legacy_reference(targets, request.frame.timing.image_time,
        request.control_environment.bullet_speed_m_s, false);
      (void)shooter.shoot(command, aimer, targets, tools::eulers(solver.R_gimbal2world(),2,1,0));
      // temp_lost 会保留旧 target_，所以“targets 非空”不等于本帧找到目标。
      // 使用 Tracker 记录的本帧真实观测结果，与 C/R 的 found_this_frame 同义。
      found = tracker.last_frame_found();
    } else {
      const auto result = processor.process(request);
      if (result.feedback.skipped) { ++report.rejected_frames; continue; }
      found = result.feedback.found_this_frame;
    }
    if (found) {
      if (!acquired) report.first_acquisition_seconds = core::Seconds(timestamp-*started).count();
      if (acquired && missed_since) {
        ++report.reacquisitions;
        report.recovery_seconds = core::Seconds(timestamp-*missed_since).count();
      }
      acquired = true; missed_since.reset();
    } else {
      ++report.misses;
      if (acquired && !missed_since) missed_since = timestamp;
    }
  }
  processor.flush_samples();
  report.evidence_key = std::string("executed:") + (synthetic ? "synthetic" : "recorded_video") +
    ":frames=" + std::to_string(report.frames);
  // Labels/real coverage/hardware latency are never inferred from detections.
  return report;
}
} // namespace auto_aim::evaluation
