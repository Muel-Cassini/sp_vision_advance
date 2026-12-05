// g1_skipped_frame_feedback：没有调用 Tracker 的帧仍必须返回**本帧**反馈。
//
// 直接调用真实 finalize_frame_feedback / make_skipped_frame_result，不经过
// 相机/CAN/ROS2，也不伪造上一帧状态。检查坏姿态、检测计划跳过、零提交时：
// 帧键与时刻来自本帧，计数全零，不得沿用上一帧 found/命令/观测时间。
#include <cstdio>
#include <string>

#include "tasks/auto_aim/armor.hpp"
#include "tasks/auto_aim/target.hpp"
#include "tasks/auto_aim/runtime/frame_processor.hpp"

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

auto_aim::core::FrameContext make_frame(std::uint64_t id, std::int64_t ms)
{
  auto_aim::core::FrameContext f;
  f.key = auto_aim::core::FrameKey{2, id};
  f.original_size = auto_aim::core::ImageSize{1440, 1080};
  f.timing.image_time =
    auto_aim::core::TimePoint{std::chrono::milliseconds(ms)};
  f.timing.meaning = auto_aim::core::TimestampMeaning::exposure_aligned;
  f.timing.image_time_error_bound = auto_aim::core::Seconds{0.001};
  f.calibration_key = "standard3";
  f.pose.q_imubody_to_imuabs_wxyz = {1, 0, 0, 0};
  f.pose.quality = auto_aim::core::PoseQuality::verified;
  return f;
}
}  // namespace

int main()
{
  using namespace auto_aim;

  std::printf("1) a skipped frame returns its own key/time with zero tracker work\n");
  {
    const auto frame = make_frame(9, 900);
    core::FrameEligibility eligibility;
    eligibility.allow_detection = false;
    eligibility.allow_state_update = false;
    eligibility.allow_predictive_crop = false;
    eligibility.detection_issue = core::FrameIssue::pose_unavailable;

    roi::DetectionPlan plan;
    plan.key = frame.key;
    plan.mode = roi::DetectionMode::skip;
    plan.reason = roi::Reason::pose_unavailable;
    runtime::DetectionExecutionCounts counts;

    const auto feedback =
      runtime::finalize_frame_feedback(frame, eligibility, plan, counts, nullptr);
    check(feedback.key.stream_epoch == frame.key.stream_epoch, "the stream epoch is current");
    check(feedback.key.frame_id == frame.key.frame_id, "the frame id is current");
    check(feedback.image_time == frame.timing.image_time, "the image time is current");
    check(feedback.executed_mode == roi::DetectionMode::skip, "the executed mode is skip");
    check(feedback.skipped, "the frame is reported as skipped");
    check(feedback.tracker_call_count == 0, "no tracker call is claimed");
    check(feedback.formal_prediction_count == 0, "no formal prediction is claimed");
    check(feedback.formal_commit_count == 0, "no commit is claimed");
    check(feedback.found_this_frame == false, "the previous found state is not reused");
    check(feedback.target_generation == 0, "no stale generation is reported");
    check(feedback.inference_count == 0, "no inference is claimed");
    check(!feedback.state_update_permitted, "state update eligibility is reported as false");
    check(
      !feedback.last_accepted_observation_time.has_value(),
      "no stale observation time is inherited");

    const auto skipped = runtime::make_skipped_frame_result(
      frame, eligibility, roi::Reason::pose_unavailable);
    check(skipped.key.frame_id == frame.key.frame_id, "the skipped result keeps the frame key");
    check(skipped.feedback.key.frame_id == frame.key.frame_id, "its feedback key is current");
    check(skipped.feedback.skipped, "the result feedback is skipped");
    check(!skipped.estimate.has_value(), "no stale estimate is attached");
    check(!skipped.command.shoot, "no stale shoot command is attached");
  }

  std::printf("2) a new frame with no tracker never reuses the previous feedback\n");
  {
    const auto first_frame = make_frame(10, 1000);
    core::FrameEligibility eligibility;
    eligibility.allow_detection = true;
    eligibility.allow_state_update = true;
    eligibility.allow_predictive_crop = true;

    roi::DetectionPlan plan;
    plan.key = first_frame.key;
    plan.mode = roi::DetectionMode::skip;
    plan.reason = roi::Reason::duplicate_frame;
    runtime::DetectionExecutionCounts counts;

    const auto first =
      runtime::finalize_frame_feedback(first_frame, eligibility, plan, counts, nullptr);

    const auto second_frame = make_frame(11, 1016);
    const auto second =
      runtime::finalize_frame_feedback(second_frame, eligibility, plan, counts, nullptr);
    check(second.key.frame_id == 11, "the second feedback carries the second frame id");
    check(second.image_time == second_frame.timing.image_time, "and the second image time");
    check(second.found_this_frame == false, "the first frame's found state is not inherited");
    check(first.image_time != second.image_time, "the two frames are independently stamped");
  }

  std::printf("m06_skipped_feedback: %d checks, %d failures\n", g_checks, g_failures);
  return g_failures == 0 ? 0 : 1;
}
