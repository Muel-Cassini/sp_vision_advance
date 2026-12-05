#ifndef AUTO_AIM__CORE__TIME_ALIGNMENT_HPP
#define AUTO_AIM__CORE__TIME_ALIGNMENT_HPP
#include "frame.hpp"
// [M02] ImuAlignment 现位于无硬件依赖的 io/imu_alignment.hpp；
// 直接包含它，make_aligned_pose 才可能离线编译/测试。
#include "io/imu_alignment.hpp"

namespace auto_aim::core
{
struct TimingCalibration
{
  // 正值：接收晚于曝光参考/IMU采样；无测量证据保持空值。
  std::optional<Seconds> camera_receive_minus_exposure, image_time_error_bound;
  std::optional<Seconds> imu_receive_minus_sample, imu_time_error_bound;
  std::string evidence_key;
};
struct FramePolicy
{
  TimePolicy observation_time_policy = TimePolicy::require_verified;
  TimePolicy crop_time_policy = TimePolicy::require_verified;
  std::optional<Seconds> max_pose_age, max_alignment_error, max_processing_age;
  // Query-axis sample distances and interpolation span; absent values inherit
  // max_pose_age and twice max_pose_age, respectively.
  std::optional<Seconds> max_imu_sample_age, max_imu_interpolation_span;
};
struct FrameSequenceState
{
  std::optional<FrameKey> last_processed;
  std::optional<TimePoint> last_image_time;
  std::string calibration_key;
};
struct ImuQuery
{
  TimePoint image_reference_time{}, imu_host_query_time{};
  std::optional<Seconds> residual_time_error_bound;
};
// 不把 -1ms 或 Aimer 延时当标定；原始时间保留，无证据不改曝光语义。
FrameTiming make_frame_timing(
  TimePoint recorded_timestamp, TimePoint host_receive_time,
  TimestampMeaning recorded_meaning, const TimingCalibration & calibration);
// 映射到 IMU 接收时间轴，明确 offset 符号；证据不足返回 nullopt。
std::optional<ImuQuery> make_imu_query(
  const FrameTiming & timing, const TimingCalibration & calibration, TimePolicy policy);
// 同一次查询供 PnP/ROI 使用；插值成功不自动提高到 verified。
AlignedPose make_aligned_pose(
  const io::ImuAlignment * alignment, const ImuQuery & query,
  const TimingCalibration & calibration);
FrameContext make_frame_context(
  FrameKey key, ImageSize original_size, const FrameTiming & timing,
  const AlignedPose & pose, const std::string & calibration_key);
// G1：空/重复/乱序不推进；姿态不可靠可检测，禁止状态测量更新及预测裁剪。
FrameEligibility evaluate_frame(
  const FrameContext & frame, const FrameSequenceState & sequence,
  const FramePolicy & policy, TimePoint processing_time);
}  // namespace auto_aim::core
#endif
