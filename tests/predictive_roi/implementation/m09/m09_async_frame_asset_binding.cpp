// M09 验收：g4_async_frame_asset_binding
//
// 完成顺序乱序/流重启/配置切换/过期结果：结果必须使用 job 自己的
// 帧/变换/权重/几何/variant；不能用当前全局 ROI 或更新旧帧。
#include <cmath>
#include <cstdio>
#include <limits>
#include <memory>
#include <string>

#include <opencv2/opencv.hpp>

#include "tasks/auto_aim/roi/network.hpp"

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

using namespace auto_aim;

core::FrameContext make_frame(std::uint64_t epoch, std::uint64_t id)
{
  core::FrameContext f;
  f.key.stream_epoch = epoch;
  f.key.frame_id = id;
  f.original_size = {1440, 1080};
  f.timing.image_time = core::TimePoint{std::chrono::milliseconds(1000)};
  f.timing.meaning = core::TimestampMeaning::exposure_aligned;
  f.calibration_key = "standard3";
  f.pose.q_imubody_to_imuabs_wxyz = {1, 0, 0, 0};
  f.pose.quality = core::PoseQuality::verified;
  return f;
}

roi::FrameTransform make_transform(const core::FrameKey & key)
{
  roi::FrameTransform transform;
  transform.key = key;
  transform.original_size = core::ImageSize{1440, 1080};
  transform.crop = core::CropRect{400, 300, 320, 240};
  transform.network_size = core::ImageSize{640, 640};
  transform.resized_size = core::ImageSize{640, 480};
  transform.scale_x = 2.0;
  transform.scale_y = 2.0;
  transform.pad_top = 80;
  transform.pad_bottom = 80;
  return transform;
}

observation::NetworkDetection make_detection(std::uint64_t id)
{
  observation::NetworkDetection d;
  d.id = id;
  d.confidence = 0.9;
  d.geometry.corners = {
    core::PixelPoint{10, 10}, core::PixelPoint{30, 10}, core::PixelPoint{30, 30},
    core::PixelPoint{10, 30}};
  d.geometry.box = core::PixelBox{10, 10, 20, 20};
  d.geometry.center = core::PixelPoint{20, 20};
  return d;
}

roi::InferenceJob make_job(const core::FrameContext & frame)
{
  roi::InferenceJob job;
  job.frame = frame;
  job.plan.key = frame.key;
  job.plan.profile = core::ExecutionProfile::corrected_baseline;
  job.plan.mode = roi::DetectionMode::predicted_roi;
  job.plan.crop = core::CropRect{400, 300, 320, 240};
  job.plan.network_size = core::ImageSize{640, 640};
  job.plan.variant_key = "native640";
  job.plan.inference_budget = 1;
  job.network_input.transform = make_transform(frame.key);
  job.network_input.bgr_u8_network_image =
    std::make_shared<cv::Mat>(640, 640, CV_8UC3, cv::Scalar(0, 0, 0));
  job.original_image = std::make_shared<cv::Mat>(1080, 1440, CV_8UC3, cv::Scalar(0, 0, 0));
  job.deadline = core::TimePoint{std::chrono::milliseconds(1080)};
  job.geometry.catalog.revision = "catalog_rev_1";
  job.configuration_revision = "config_rev_1";
  job.variant_key = "native640";
  job.expected_definition={"legacy_yolo11_weights","yolo11_four_keypoints_sorted_v1"};
  return job;
}

roi::AsyncResultEnvelope make_result(const roi::InferenceJob & job)
{
  roi::AsyncResultEnvelope result;
  result.key = job.frame.key;
  result.transform = job.network_input.transform;
  result.detections.key = job.frame.key;
  result.detections.definition.weights_key = "legacy_yolo11_weights";
  result.detections.definition.keypoint_definition_key = "yolo11_four_keypoints_sorted_v1";
  result.detections.detections.push_back(make_detection(7));
  result.configuration_revision = job.configuration_revision;
  result.geometry_catalog_revision = job.geometry.catalog.revision;
  result.variant_key = job.variant_key;
  result.completed_at = core::TimePoint{std::chrono::milliseconds(1040)};
  return result;
}

}  // namespace

int main()
{
  const auto frame = make_frame(4, 21);
  const auto job = make_job(frame);
  const auto active = frame.key;

  std::printf("1) a result that belongs to its own job is accepted\n");
  {
    const auto result = make_result(job);
    check(
      roi::validate_async_result_binding(result, job, active) == roi::Reason::none,
      "the matching result is accepted");
  }

  std::printf("2) a result from another frame/stream never writes back\n");
  {
    auto result = make_result(job);
    result.key.frame_id = 22;
    result.detections.key = result.key;
    check(
      roi::validate_async_result_binding(result, job, active) == roi::Reason::frame_mismatch,
      "a result with another frame id is rejected");

    auto stale_stream = make_result(job);
    stale_stream.key.stream_epoch = 3;
    stale_stream.detections.key = stale_stream.key;
    check(
      roi::validate_async_result_binding(stale_stream, job, active) ==
        roi::Reason::stream_changed,
      "a result from a previous stream epoch is rejected");

    // job 与 result 自洽，但它所属的流的代次已被新流替换：迟到结果必须丢弃。
    auto newer_active_stream = active;
    newer_active_stream.stream_epoch = active.stream_epoch + 1;
    check(
      roi::validate_async_result_binding(make_result(job), job, newer_active_stream) ==
        roi::Reason::stream_changed,
      "a late result from a replaced stream is rejected even when it matches its own job");

    auto mismatched_detections = make_result(job);
    mismatched_detections.detections.key.frame_id = 99;
    check(
      roi::validate_async_result_binding(mismatched_detections, job, active) ==
        roi::Reason::frame_mismatch,
      "detections bound to another frame inside the envelope are rejected");
  }

  std::printf("3) a result may not borrow the current global ROI or a later transform\n");
  {
    auto result = make_result(job);
    result.transform.crop = core::CropRect{0, 0, 1440, 1080};
    result.transform.scale_x = 640.0 / 1440.0;
    result.transform.scale_y = 640.0 / 1080.0;
    result.transform.resized_size = core::ImageSize{640, 480};
    check(
      roi::validate_async_result_binding(result, job, active) == roi::Reason::invalid_transform,
      "a result that substitutes the global full-frame ROI is rejected");

    auto result_pad = make_result(job);
    result_pad.transform.pad_top = 0;
    check(
      roi::validate_async_result_binding(result_pad, job, active) ==
        roi::Reason::invalid_transform,
      "a different padding is rejected");
  }

  std::printf("4) configuration / geometry / variant are all bound to the job\n");
  {
    auto result = make_result(job);
    result.configuration_revision = "config_rev_2";
    check(
      roi::validate_async_result_binding(result, job, active) ==
        roi::Reason::inconsistent_feedback,
      "a configuration switch after job creation is rejected");

    auto geometry = make_result(job);
    geometry.geometry_catalog_revision = "catalog_rev_2";
    check(
      roi::validate_async_result_binding(geometry, job, active) ==
        roi::Reason::geometry_definition_mismatch,
      "a geometry catalog switch after job creation is rejected");

    auto variant = make_result(job);
    variant.variant_key = "small320";
    check(
      roi::validate_async_result_binding(variant, job, active) ==
        roi::Reason::unsupported_backend,
      "a result produced by another input variant is rejected");
  }

  std::printf("5) deadline and completion ordering are enforced\n");
  {
    auto late = make_result(job);
    late.completed_at = core::TimePoint{std::chrono::milliseconds(1200)};
    check(
      roi::validate_async_result_binding(late, job, active) == roi::Reason::stale_prior,
      "a result completed after the deadline is rejected");

    auto missing_time = make_result(job);
    missing_time.completed_at = core::TimePoint{};
    check(
      roi::validate_async_result_binding(missing_time, job, active) == roi::Reason::stale_prior,
      "a result without a completion time cannot prove it met the deadline");

    auto before_image = make_result(job);
    before_image.completed_at = core::TimePoint{std::chrono::milliseconds(900)};
    check(
      roi::validate_async_result_binding(before_image, job, active) ==
        roi::Reason::stale_prior,
      "a completion time before the job's own image time is rejected");
  }

  std::printf("6) malformed detections and malformed jobs are rejected\n");
  {
    auto nan_corner = make_result(job);
    nan_corner.detections.detections[0].geometry.corners[2].x =
      std::numeric_limits<double>::quiet_NaN();
    check(
      roi::validate_async_result_binding(nan_corner, job, active) ==
        roi::Reason::invalid_detection_geometry,
      "a non-finite detector corner is rejected");

    auto zero_id = make_result(job);
    zero_id.detections.detections[0].id = 0;
    check(
      roi::validate_async_result_binding(zero_id, job, active) ==
        roi::Reason::invalid_detection_geometry,
      "a detection without a stable observation id is rejected");

    auto bad_plan = job;
    bad_plan.plan.key.frame_id = 99;
    const auto result = make_result(job);
    check(
      roi::validate_async_result_binding(result, bad_plan, active) ==
        roi::Reason::frame_mismatch,
      "a job whose plan targets another frame is rejected");

    auto empty_input = job;
    empty_input.network_input.bgr_u8_network_image = std::make_shared<cv::Mat>();
    check(
      roi::validate_async_result_binding(result, empty_input, active) ==
        roi::Reason::invalid_transform,
      "a job with empty network input is rejected");

    auto empty_original = job;
    empty_original.original_image = std::make_shared<cv::Mat>();
    check(
      roi::validate_async_result_binding(result, empty_original, active) ==
        roi::Reason::invalid_transform,
      "a job with no owned original image is rejected");
  }

  std::printf("checks=%d failures=%d\n", g_checks, g_failures);
  return g_failures == 0 ? 0 : 1;
}
