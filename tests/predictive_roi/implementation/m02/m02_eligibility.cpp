// M02 主责验收：g1_eligibility_epoch_and_age
//
// 测试计划原文：
//   "缺姿态可检测但不得更新/裁剪；重复乱序/超龄跳过；流重启相同帧号不混旧结果，
//    标定变化清理先验"
//
// 关键：检测资格与更新/裁剪资格必须**独立**判定。
// 缺姿态时仍可全图检测，但绝不能做测量更新或预测裁剪。

#include <chrono>
#include <cstdio>
#include <string>

#include "io/imu_alignment.hpp"
#include "tasks/auto_aim/core/time_alignment.hpp"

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

using auto_aim::core::Clock;
using auto_aim::core::FrameContext;
using auto_aim::core::FrameEligibility;
using auto_aim::core::FrameIssue;
using auto_aim::core::FrameKey;
using auto_aim::core::FramePolicy;
using auto_aim::core::FrameSequenceState;
using auto_aim::core::ImageSize;
using auto_aim::core::PoseQuality;
using auto_aim::core::Seconds;
using auto_aim::core::TimePoint;

TimePoint ms_at(TimePoint origin, double ms)
{
  return origin + std::chrono::duration_cast<Clock::duration>(
                    std::chrono::duration<double, std::milli>(ms));
}

// 构造一个默认良性的帧上下文：1280x1024，姿态 verified，有误差界。
FrameContext good_frame(
  FrameKey key, TimePoint image_time, PoseQuality quality = PoseQuality::verified)
{
  auto_aim::core::FrameTiming timing;
  timing.image_time = image_time;
  timing.recorded_timestamp = image_time;
  timing.host_receive_time = image_time;
  timing.meaning = auto_aim::core::TimestampMeaning::exposure_aligned;
  timing.clock_mapping_key = "calib-A";
  timing.image_time_error_bound = Seconds{0.001};

  auto_aim::core::AlignedPose pose;
  pose.image_reference_time = image_time;
  pose.imu_host_query_time = image_time;
  pose.sample_before = image_time - std::chrono::milliseconds(1);
  pose.sample_after = image_time + std::chrono::milliseconds(1);
  pose.time_error_bound = Seconds{0.001};
  pose.quality = quality;

  auto_aim::core::FrameContext frame;
  frame.key = key;
  frame.original_size = ImageSize{1280, 1024};
  frame.timing = timing;
  frame.pose = pose;
  frame.calibration_key = "calib-A";
  return frame;
}

}  // namespace

int main()
{
  const TimePoint origin{};

  // -------------------------------------------------------------------
  // 1. 良性帧：三项资格全部授予
  // -------------------------------------------------------------------
  std::printf("1) a fully verified frame gets all three capabilities\n");
  {
    const auto frame = good_frame(FrameKey{1, 10}, ms_at(origin, 100.0));
    FrameSequenceState sequence;
    FramePolicy policy;
    policy.max_pose_age = Seconds{0.1};

    const auto e = auto_aim::core::evaluate_frame(frame, sequence, policy, ms_at(origin, 105.0));
    check(e.allow_detection, "detection must be allowed");
    check(e.allow_state_update, "state update must be allowed");
    check(e.allow_predictive_crop, "predictive crop must be allowed");
    check(e.detection_issue == FrameIssue::none, "no detection issue");
    check(e.update_issue == FrameIssue::none, "no update issue");
    check(e.crop_issue == FrameIssue::none, "no crop issue");
  }

  // -------------------------------------------------------------------
  // 2. 缺姿态：可检测，但不得更新/裁剪（核心断言）
  // -------------------------------------------------------------------
  std::printf("2) missing pose: detection yes, update/crop NO\n");
  {
    const auto frame =
      good_frame(FrameKey{1, 10}, ms_at(origin, 100.0), PoseQuality::unavailable);
    FrameSequenceState sequence;
    FramePolicy policy;

    const auto e = auto_aim::core::evaluate_frame(frame, sequence, policy, ms_at(origin, 105.0));
    check(e.allow_detection, "detection must still be allowed without a pose");
    check(!e.allow_state_update, "state update must be DENIED without a pose");
    check(!e.allow_predictive_crop, "predictive crop must be DENIED without a pose");
    check(
      e.update_issue == FrameIssue::pose_unavailable,
      "update_issue must explain the missing pose");
  }

  // -------------------------------------------------------------------
  // 3. 旧路径姿态（legacy_unverified）：严格策略下拒绝更新
  // -------------------------------------------------------------------
  std::printf("3) legacy_unverified pose is refused by require_verified\n");
  {
    const auto frame =
      good_frame(FrameKey{1, 10}, ms_at(origin, 100.0), PoseQuality::legacy_unverified);
    FrameSequenceState sequence;
    FramePolicy policy;
    policy.observation_time_policy = auto_aim::core::TimePolicy::require_verified;

    const auto e = auto_aim::core::evaluate_frame(frame, sequence, policy, ms_at(origin, 105.0));
    check(e.allow_detection, "detection still allowed");
    check(!e.allow_state_update, "legacy_unverified must not support state update under strict policy");
    check(
      e.update_issue == FrameIssue::unverified_alignment,
      "update_issue must be unverified_alignment");

    // 兼容策略同样拒绝无时间依据的 legacy 姿态。
    FramePolicy compat;
    compat.observation_time_policy = auto_aim::core::TimePolicy::bounded_receive_time_compatibility;
    const auto e2 = auto_aim::core::evaluate_frame(frame, sequence, compat, ms_at(origin, 105.0));
    check(!e2.allow_state_update, "compat policy must refuse legacy_unverified timing");
  }

  // -------------------------------------------------------------------
  // 4. 重复帧被拒（不推进）
  // -------------------------------------------------------------------
  std::printf("4) duplicate frame is rejected\n");
  {
    const auto frame = good_frame(FrameKey{1, 10}, ms_at(origin, 100.0));
    FrameSequenceState sequence;
    sequence.last_processed = FrameKey{1, 10};  // 同一位
    sequence.last_image_time = ms_at(origin, 100.0);
    FramePolicy policy;

    const auto e = auto_aim::core::evaluate_frame(frame, sequence, policy, ms_at(origin, 105.0));
    check(!e.allow_detection, "a duplicate frame must not be detected again");
    check(
      e.detection_issue == FrameIssue::duplicate_frame,
      "detection_issue must be duplicate_frame");
  }

  // -------------------------------------------------------------------
  // 5. 乱序帧被拒
  // -------------------------------------------------------------------
  std::printf("5) out-of-order frame is rejected\n");
  {
    const auto frame = good_frame(FrameKey{1, 10}, ms_at(origin, 100.0));
    FrameSequenceState sequence;
    sequence.last_processed = FrameKey{1, 11};
    sequence.last_image_time = ms_at(origin, 200.0);  // 已处理更晚的帧
    FramePolicy policy;

    const auto e = auto_aim::core::evaluate_frame(frame, sequence, policy, ms_at(origin, 205.0));
    check(!e.allow_detection, "an out-of-order frame must be rejected");
    check(
      e.detection_issue == FrameIssue::out_of_order_frame,
      "detection_issue must be out_of_order_frame");
  }

  // -------------------------------------------------------------------
  // 6. 流重启：相同 frame_id 不得混旧结果
  // -------------------------------------------------------------------
  std::printf("6) stream restart with a reused frame id must not reuse old results\n");
  {
    // 上一个 epoch 处理过 frame_id=10；新 epoch 的 frame_id=10 是不同帧。
    const auto frame = good_frame(FrameKey{2, 10}, ms_at(origin, 100.0));
    FrameSequenceState sequence;
    sequence.last_processed = FrameKey{1, 10};  // 旧 epoch
    sequence.last_image_time = ms_at(origin, 50.0);
    FramePolicy policy;

    const auto e = auto_aim::core::evaluate_frame(frame, sequence, policy, ms_at(origin, 105.0));
    check(
      !e.allow_detection, "a frame from a new epoch must not inherit the old epoch's result");
    check(
      e.detection_issue == FrameIssue::stream_changed,
      "detection_issue must be stream_changed");
  }

  // -------------------------------------------------------------------
  // 7. 超龄：姿态过期
  // -------------------------------------------------------------------
  std::printf("7) stale pose is rejected by max_pose_age\n");
  {
    const auto frame = good_frame(FrameKey{1, 10}, ms_at(origin, 100.0));
    FrameSequenceState sequence;
    FramePolicy policy;
    policy.max_pose_age = Seconds{0.010};  // 10ms

    // 处理时刻距图像时间 50ms，远超 10ms 姿态年龄上限。
    const auto e = auto_aim::core::evaluate_frame(frame, sequence, policy, ms_at(origin, 150.0));
    check(e.allow_detection, "detection does not depend on pose age");
    check(!e.allow_state_update, "a stale pose must not support state update");
    check(e.update_issue == FrameIssue::stale_pose, "update_issue must be stale_pose");
  }

  // -------------------------------------------------------------------
  // 8. 处理超龄：deadline_exceeded
  // -------------------------------------------------------------------
  std::printf("8) excessive processing age rejects the frame\n");
  {
    const auto frame = good_frame(FrameKey{1, 10}, ms_at(origin, 100.0));
    FrameSequenceState sequence;
    FramePolicy policy;
    policy.max_processing_age = Seconds{0.020};  // 20ms

    const auto e = auto_aim::core::evaluate_frame(frame, sequence, policy, ms_at(origin, 200.0));
    check(!e.allow_detection, "processing far past the limit must be rejected");
    check(
      e.detection_issue == FrameIssue::deadline_exceeded,
      "detection_issue must be deadline_exceeded");
  }

  // -------------------------------------------------------------------
  // 9. 标定变化：拒绝更新（必须先清理先验）
  // -------------------------------------------------------------------
  std::printf("9) calibration change must reject the update\n");
  {
    auto frame = good_frame(FrameKey{1, 10}, ms_at(origin, 100.0));
    frame.calibration_key = "calib-B";  // 新标定

    FrameSequenceState sequence;
    sequence.calibration_key = "calib-A";  // 旧先验来自 A
    FramePolicy policy;

    const auto e = auto_aim::core::evaluate_frame(frame, sequence, policy, ms_at(origin, 105.0));
    check(e.allow_detection, "detection may still proceed on a recalibrated frame");
    check(!e.allow_state_update, "a calibration change must not be updated into the old prior");
    check(
      e.update_issue == FrameIssue::calibration_mismatch,
      "update_issue must be calibration_mismatch");
  }

  // -------------------------------------------------------------------
  // 10. 空图像被拒
  // -------------------------------------------------------------------
  std::printf("10) empty image is rejected\n");
  {
    auto frame = good_frame(FrameKey{1, 10}, ms_at(origin, 100.0));
    frame.original_size = ImageSize{0, 0};
    FrameSequenceState sequence;
    FramePolicy policy;

    const auto e = auto_aim::core::evaluate_frame(frame, sequence, policy, ms_at(origin, 105.0));
    check(!e.allow_detection, "an empty image must not be detected");
    check(e.detection_issue == FrameIssue::empty_image, "detection_issue must be empty_image");
  }

  // -------------------------------------------------------------------
  // 11. 严格策略下缺时钟映射键被拒
  // -------------------------------------------------------------------
  std::printf("11) missing clock mapping key under require_verified\n");
  {
    auto frame = good_frame(FrameKey{1, 10}, ms_at(origin, 100.0));
    frame.timing.clock_mapping_key.clear();
    FrameSequenceState sequence;
    FramePolicy policy;
    policy.observation_time_policy = auto_aim::core::TimePolicy::require_verified;

    const auto e = auto_aim::core::evaluate_frame(frame, sequence, policy, ms_at(origin, 105.0));
    check(e.allow_detection && !e.allow_state_update && !e.allow_predictive_crop,
      "missing mapping permits detection only, without granting update or crop");
    check(
      e.update_issue == FrameIssue::missing_clock_mapping,
      "update_issue must be missing_clock_mapping");
  }

  // -------------------------------------------------------------------
  // 12. 几何不混入时间资格：本函数不检查几何
  // -------------------------------------------------------------------
  std::printf("12) geometry is NOT part of the time eligibility decision\n");
  {
    // FrameContext 不含任何几何字段；即使几何完全未知，
    // evaluate_frame 也不得因此拒绝检测——几何判定属于下游。
    const auto frame = good_frame(FrameKey{1, 10}, ms_at(origin, 100.0));
    FrameSequenceState sequence;
    FramePolicy policy;

    const auto e = auto_aim::core::evaluate_frame(frame, sequence, policy, ms_at(origin, 105.0));
    check(
      e.allow_detection,
      "time eligibility must not depend on geometry; unknown geometry must not block detection");
  }

  // -------------------------------------------------------------------
  // 13. 对齐误差超过上限：拒绝裁剪但允许更新
  // -------------------------------------------------------------------
  std::printf("13) excessive alignment error blocks crop but not update\n");
  {
    auto frame = good_frame(FrameKey{1, 10}, ms_at(origin, 100.0));
    frame.pose.time_error_bound = Seconds{0.050};  // 50ms，很大
    FrameSequenceState sequence;
    FramePolicy policy;
    policy.max_alignment_error = Seconds{0.010};  // 上限 10ms

    const auto e = auto_aim::core::evaluate_frame(frame, sequence, policy, ms_at(origin, 105.0));
    check(e.allow_detection, "detection unaffected");
    check(e.allow_state_update, "a loose bound may still permit a measurement update");
    check(!e.allow_predictive_crop, "crop must be denied when alignment error exceeds the limit");
  }

  std::printf("m02_eligibility: %d checks, %d failures\n", g_checks, g_failures);
  return g_failures == 0 ? 0 : 1;
}
