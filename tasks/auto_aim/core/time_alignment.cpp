// M02 实现：时间映射与帧资格判定。
//
// 契约依据（CONTRACT_DECISIONS v1 + M02 提示词）：
//   契约 4：相机 SDK 返回/CAN 接收时间不自动等于曝光/采样时间。
//   契约 5：禁止负 dt；ROI 查询不得写正式状态。
//   提示词 3：camera_rx - exposure = dc，imu_rx - sample = di，
//             image = camera_rx - dc，按接收轴 query = image + di。
//             已映射曝光不再减 dc。
//   提示词 4：插值成功后不自动升级 verified；无证据保持 unknown/legacy。
//   提示词 5：evaluate_frame 独立给检测/更新/裁剪资格，几何不混入时间资格。

#include "time_alignment.hpp"

#include <cmath>

namespace auto_aim::core
{
namespace
{

// Seconds 是 duration<double>，不能直接与 steady_clock::time_point 相减
// （会得到不同 duration 类型的 time_point）。统一先转成时钟原生 duration。
TimePoint shift_time(TimePoint base, const Seconds & offset)
{
  return base + std::chrono::duration_cast<Clock::duration>(offset);
}

Seconds duration_between(TimePoint later, TimePoint earlier)
{
  return std::chrono::duration<double>(later - earlier);
}

bool is_finite_seconds(const Seconds & value) { return std::isfinite(value.count()); }

// 两个可选误差界限相加；任一缺失则结果缺失（不凭空声称精度）。
std::optional<Seconds> combine_bounds(
  const std::optional<Seconds> & a, const std::optional<Seconds> & b)
{
  if (!a.has_value() || !b.has_value() || !is_finite_seconds(*a) ||
      !is_finite_seconds(*b) || a->count() < 0 || b->count() < 0) return std::nullopt;
  Seconds total{0};
  if (a.has_value()) total += *a;
  if (b.has_value()) total += *b;
  return total;
}

bool quaternion_usable(const std::array<double, 4> & q)
{
  for (double c : q)
    if (!std::isfinite(c)) return false;
  // 允许轻微非单位（CAN 量化误差），但零四元数或严重失真必须拒绝。
  const double norm2 = q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3];
  return norm2 > 1e-6 && std::isfinite(norm2);
}

}  // namespace

FrameTiming make_frame_timing(
  TimePoint recorded_timestamp, TimePoint host_receive_time,
  TimestampMeaning recorded_meaning, const TimingCalibration & calibration)
{
  FrameTiming timing;
  timing.recorded_timestamp = recorded_timestamp;
  timing.host_receive_time = host_receive_time;
  timing.clock_mapping_key = calibration.evidence_key;

  if (recorded_meaning == TimestampMeaning::exposure_aligned) {
    // 提示词 3：已映射曝光**不再减 dc**，否则会重复扣减。
    timing.image_time = recorded_timestamp;
    timing.meaning = TimestampMeaning::exposure_aligned;
    timing.image_time_error_bound = calibration.image_time_error_bound;
    return timing;
  }

  // 其余情形（host_sdk_return / unknown）：只有拿到 dc 证据才能映射到曝光时刻。
  const auto & dc = calibration.camera_receive_minus_exposure;
  if (dc.has_value() && is_finite_seconds(*dc)) {
    // 提示词 3 的核心映射：image = camera_rx - dc。
    timing.image_time = shift_time(recorded_timestamp, -*dc);
    timing.meaning = TimestampMeaning::exposure_aligned;
    // dc 本身的不确定度必须计入，不能声称"已对齐 = 精确"。
    timing.image_time_error_bound = calibration.image_time_error_bound;
    return timing;
  }

  // 提示词 4：无证据保持 unknown，原始时间保留，不猜曝光时刻。
  timing.image_time = recorded_timestamp;
  timing.meaning = recorded_meaning == TimestampMeaning::host_sdk_return
                     ? TimestampMeaning::host_sdk_return
                     : TimestampMeaning::unknown;
  timing.image_time_error_bound = std::nullopt;
  return timing;
}

std::optional<ImuQuery> make_imu_query(
  const FrameTiming & timing, const TimingCalibration & calibration, TimePolicy policy)
{
  const auto & di = calibration.imu_receive_minus_sample;
  const bool has_di = di.has_value() && is_finite_seconds(*di);
  const bool exposure_mapped = timing.meaning == TimestampMeaning::exposure_aligned;

  ImuQuery query;
  query.image_reference_time = timing.image_time;

  if (policy == TimePolicy::require_verified) {
    // 严格策略：必须同时有曝光映射证据与 IMU 采样偏移证据。
    if (!exposure_mapped) return std::nullopt;
    if (!has_di) return std::nullopt;

    // 提示词 3：在接收轴上查询 = image + di。
    query.imu_host_query_time = shift_time(timing.image_time, *di);
    query.residual_time_error_bound = combine_bounds(
      timing.image_time_error_bound, calibration.imu_time_error_bound);
    return query;
  }

  // bounded_receive_time_compatibility：
  // 无 di 证据时退化为"把 image_time 当作接收轴"的旧行为，
  // 但必须把这一退化如实体现在残余误差里，而不是假装已对齐。
  if (has_di) {
    query.imu_host_query_time = shift_time(timing.image_time, *di);
    query.residual_time_error_bound = combine_bounds(
      timing.image_time_error_bound, calibration.imu_time_error_bound);
    return query;
  }

  query.imu_host_query_time = timing.image_time;
  // di 未知：残余误差至少包含图像时间的不确定度；若连它也没有则保持空
  // （由 evaluate_frame 按 policy.max_alignment_error 决定是否放行）。
  query.residual_time_error_bound.reset();
  return query;
}

AlignedPose make_aligned_pose(
  const io::ImuAlignment * alignment, const ImuQuery & query,
  const TimingCalibration & calibration)
{
  AlignedPose pose;
  pose.image_reference_time = query.image_reference_time;
  pose.imu_host_query_time = query.imu_host_query_time;
  pose.time_error_bound = query.residual_time_error_bound;

  // 没有对齐记录：不可用，四元数保持单位阵，绝不伪造姿态。
  if (alignment == nullptr) {
    pose.quality = PoseQuality::unavailable;
    return pose;
  }

  pose.sample_before = alignment->host_receive_before;
  pose.sample_after = alignment->host_receive_after;

  if (!alignment->bracketed || alignment->requested_time != query.imu_host_query_time ||
      alignment->host_receive_before >= alignment->host_receive_after ||
      query.imu_host_query_time < alignment->host_receive_before ||
      query.imu_host_query_time > alignment->host_receive_after) {
    // 未形成包围就不能声称该时刻的姿态；即使四元数本身合法。
    pose.quality = PoseQuality::unavailable;
    return pose;
  }

  const auto q = alignment->q;
  const std::array<double, 4> raw{q.w(), q.x(), q.y(), q.z()};
  if (!quaternion_usable(raw)) {
    pose.quality = PoseQuality::unavailable;
    return pose;
  }

  // 单位化：CAN 量化为 1e-4，原始四元数通常不是严格单位。
  // 坐标方向：q 表示 imubody -> imuabs，与 AlignedPose 字段命名一致。
  const Eigen::Quaterniond normalized = q.normalized();
  pose.q_imubody_to_imuabs_wxyz = {
    normalized.w(), normalized.x(), normalized.y(), normalized.z()};

  // 提示词 4：**插值成功不自动升级 verified**。
  // 质量分级只看证据：
  //   verified        需要真实标定证据键 + 误差界限
  //   bounded         有误差界限但无标定证据键
  //   legacy_unverified 包围成功但完全没有误差证据（旧路径）
  const bool has_bound = query.residual_time_error_bound.has_value() &&
    calibration.image_time_error_bound.has_value() && calibration.imu_time_error_bound.has_value();
  const bool has_calibration_evidence = !calibration.evidence_key.empty() &&
    calibration.imu_receive_minus_sample.has_value();

  if (has_bound && has_calibration_evidence) {
    pose.quality = PoseQuality::verified;
  } else if (has_bound) {
    pose.quality = PoseQuality::bounded;
  } else {
    pose.quality = PoseQuality::legacy_unverified;
  }

  return pose;
}

FrameContext make_frame_context(
  FrameKey key, ImageSize original_size, const FrameTiming & timing, const AlignedPose & pose,
  const std::string & calibration_key)
{
  FrameContext frame;
  frame.key = key;
  frame.original_size = original_size;
  frame.timing = timing;
  frame.pose = pose;
  frame.calibration_key = calibration_key;
  return frame;
}

FrameEligibility evaluate_frame(
  const FrameContext & frame, const FrameSequenceState & sequence, const FramePolicy & policy,
  TimePoint processing_time)
{
  FrameEligibility eligibility;

  // -------------------------------------------------------------------
  // 1. 检测资格：只与帧本身和时序有关，与姿态/几何无关。
  // -------------------------------------------------------------------
  bool detection_ok = true;

  if (frame.original_size.width <= 0 || frame.original_size.height <= 0) {
    eligibility.detection_issue = FrameIssue::empty_image;
    detection_ok = false;
  }

  // 流重启：帧号可能被重新使用，绝不能与旧 epoch 的结果混用。
  if (detection_ok && sequence.last_processed.has_value() &&
      sequence.last_processed->stream_epoch != frame.key.stream_epoch) {
    eligibility.detection_issue = FrameIssue::stream_changed;
    detection_ok = false;
  }

  // 重复帧：同一 epoch 同一 frame_id 已经处理过。
  if (detection_ok && sequence.last_processed.has_value() &&
      sequence.last_processed->stream_epoch == frame.key.stream_epoch &&
      sequence.last_processed->frame_id == frame.key.frame_id) {
    eligibility.detection_issue = FrameIssue::duplicate_frame;
    detection_ok = false;
  }

  // 乱序：图像时间早于已处理的最新图像时间。
  if (detection_ok && sequence.last_image_time.has_value() &&
      frame.timing.image_time < *sequence.last_image_time) {
    eligibility.detection_issue = FrameIssue::out_of_order_frame;
    detection_ok = false;
  }

  // 处理过久：超过策略允许的处理延迟。
  if (detection_ok && policy.max_processing_age.has_value() &&
      duration_between(processing_time, frame.timing.image_time) > *policy.max_processing_age) {
    eligibility.detection_issue = FrameIssue::deadline_exceeded;
    detection_ok = false;
  }

  eligibility.allow_detection = detection_ok;

  // -------------------------------------------------------------------
  // 2. 测量更新资格：检测可用 + 姿态可靠 + 姿态不过期 + 标定一致。
  //    这里**不**检查可裁剪性，避免把"能更新"和"能裁剪"混为一谈。
  // -------------------------------------------------------------------
  bool update_ok = eligibility.allow_detection;
  if (update_ok && !quaternion_usable(frame.pose.q_imubody_to_imuabs_wxyz)) {
    eligibility.update_issue = FrameIssue::invalid_quaternion;
    update_ok = false;
  }
  if (update_ok && policy.observation_time_policy == TimePolicy::require_verified &&
      frame.timing.clock_mapping_key.empty()) {
    eligibility.update_issue = FrameIssue::missing_clock_mapping;
    update_ok = false;
  }


  if (update_ok && frame.pose.image_reference_time != frame.timing.image_time) {
    eligibility.update_issue = FrameIssue::unverified_alignment;
    update_ok = false;
  }

  if (update_ok) {
    switch (frame.pose.quality) {
      case PoseQuality::unavailable:
        eligibility.update_issue = FrameIssue::pose_unavailable;
        update_ok = false;
        break;
      case PoseQuality::legacy_unverified:
        // A short IMU bracket does not establish camera/IMU clock alignment.
        eligibility.update_issue = FrameIssue::unverified_alignment;
        update_ok = false;
        break;
      case PoseQuality::bounded:
        // Compatibility is an explicit bounded-error policy, not permission to
        // consume observations with an unknown offset or residual uncertainty.
        if (policy.observation_time_policy == TimePolicy::require_verified ||
            !frame.pose.time_error_bound || !policy.max_alignment_error ||
            !is_finite_seconds(*frame.pose.time_error_bound) ||
            frame.pose.time_error_bound->count() < 0 ||
            !is_finite_seconds(*policy.max_alignment_error) ||
            policy.max_alignment_error->count() <= 0 ||
            *frame.pose.time_error_bound > *policy.max_alignment_error) {
          eligibility.update_issue = FrameIssue::unverified_alignment;
          update_ok = false;
        }
        break;
      case PoseQuality::verified:
        break;
    }
  }

  if (update_ok && policy.max_pose_age.has_value() &&
      duration_between(processing_time, frame.pose.image_reference_time) > *policy.max_pose_age) {
    eligibility.update_issue = FrameIssue::stale_pose;
    update_ok = false;
  }

  // Age of the re-labelled image reference cannot bound real IMU samples.
  if (update_ok && (frame.pose.sample_before || frame.pose.sample_after ||
                    policy.max_imu_sample_age || policy.max_imu_interpolation_span)) {
    const auto & pose = frame.pose;
    if (!pose.sample_before || !pose.sample_after || !pose.imu_host_query_time ||
        *pose.sample_before >= *pose.sample_after ||
        *pose.imu_host_query_time < *pose.sample_before || *pose.imu_host_query_time > *pose.sample_after) {
      eligibility.update_issue = FrameIssue::unverified_alignment;
      update_ok = false;
    } else {
      const auto sample_limit = policy.max_imu_sample_age ? policy.max_imu_sample_age : policy.max_pose_age;
      const auto span_limit = policy.max_imu_interpolation_span ? policy.max_imu_interpolation_span :
        (policy.max_pose_age ? std::optional<Seconds>(*policy.max_pose_age * 2) : std::nullopt);
      if ((sample_limit && (!is_finite_seconds(*sample_limit) || sample_limit->count() <= 0)) ||
          (span_limit && (!is_finite_seconds(*span_limit) || span_limit->count() <= 0)) ||
          (sample_limit && (duration_between(*pose.imu_host_query_time, *pose.sample_before) > *sample_limit ||
                            duration_between(*pose.sample_after, *pose.imu_host_query_time) > *sample_limit)) ||
          (span_limit && duration_between(*pose.sample_after, *pose.sample_before) > *span_limit)) {
        eligibility.update_issue = FrameIssue::stale_pose;
        update_ok = false;
      }
    }
  }

  // 标定变化：必须先清理先验，不能拿旧标定的状态继续更新。
  if (update_ok && !sequence.calibration_key.empty() && !frame.calibration_key.empty() &&
      sequence.calibration_key != frame.calibration_key) {
    eligibility.update_issue = FrameIssue::calibration_mismatch;
    update_ok = false;
  }

  eligibility.allow_state_update = update_ok;

  // -------------------------------------------------------------------
  // 3. 预测裁剪资格：更新可用 + 裁剪时间策略满足 + 对齐误差在限内。
  // -------------------------------------------------------------------
  bool crop_ok = update_ok;

  if (crop_ok && policy.crop_time_policy == TimePolicy::require_verified) {
    if (frame.pose.quality != PoseQuality::verified) {
      eligibility.crop_issue = FrameIssue::unverified_alignment;
      crop_ok = false;
    }
  }

  if (crop_ok && policy.max_alignment_error.has_value()) {
    // 没有误差界限时不能声称"误差在限内"。
    if (!frame.pose.time_error_bound.has_value()) {
      eligibility.crop_issue = FrameIssue::unverified_alignment;
      crop_ok = false;
    } else if (*frame.pose.time_error_bound > *policy.max_alignment_error) {
      eligibility.crop_issue = FrameIssue::stale_pose;
      crop_ok = false;
    }
  }

  eligibility.allow_predictive_crop = crop_ok;
  return eligibility;
}

}  // namespace auto_aim::core
