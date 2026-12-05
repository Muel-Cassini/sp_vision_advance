#ifndef AUTO_AIM__CORE__FRAME_HPP
#define AUTO_AIM__CORE__FRAME_HPP

// V3 审阅稿：跨检测/估计/ROI 的数据契约，只依赖标准库，不含函数体。
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>
#include "geometry.hpp"

namespace auto_aim::core
{
using Clock = std::chrono::steady_clock;
using TimePoint = Clock::time_point;
using Seconds = std::chrono::duration<double>;
using FrameId = std::uint64_t;
enum class ExecutionProfile { upstream_reference, corrected_baseline };
struct FrameKey { std::uint64_t stream_epoch = 0; FrameId frame_id = 0; };
struct ImageSize { int width = 0; int height = 0; };
// 半开区间 [x,x+width)、[y,y+height)。
struct CropRect { int x = 0; int y = 0; int width = 0; int height = 0; };
struct PixelPoint { double x = 0; double y = 0; };
struct PixelBox { double x = 0; double y = 0; double width = 0; double height = 0; };
// 一次真实推理的网络输入映射：裁剪、缩放与补边。
// 同一帧内不同观测可以有各自的裁剪（局部定位），因此它必须能随单条观测保存，
// 不能一律沿用批次级（主检测器）的变换。
struct FrameTransform
{
  FrameKey key;
  ImageSize original_size;
  CropRect crop;
  ImageSize network_size;
  ImageSize resized_size;
  // 来自实际整数 resize 结果，不复用理想 scale 掩盖横纵舍入差异。
  double scale_x = 0;
  double scale_y = 0;
  int pad_left = 0;
  int pad_top = 0;
  int pad_right = 0;
  int pad_bottom = 0;
};
enum class TimestampMeaning { unknown, host_sdk_return, exposure_aligned };
enum class PoseQuality { unavailable, legacy_unverified, bounded, verified };
enum class TimePolicy { require_verified, bounded_receive_time_compatibility };

struct FrameTiming
{
  TimePoint recorded_timestamp{}, image_time{}, host_receive_time{};
  TimestampMeaning meaning = TimestampMeaning::unknown;
  std::optional<Seconds> image_time_error_bound;
  std::string clock_mapping_key;
};
struct AlignedPose
{
  std::array<double, 4> q_imubody_to_imuabs_wxyz{1, 0, 0, 0};
  TimePoint image_reference_time{};
  std::optional<TimePoint> imu_host_query_time, sample_before, sample_after;
  std::optional<Seconds> time_error_bound;
  PoseQuality quality = PoseQuality::unavailable;
};
struct FrameContext
{
  // 流重启换 epoch，避免重置后的 frame_id 复用旧结果。
  FrameKey key;
  ImageSize original_size;
  FrameTiming timing;
  AlignedPose pose;
  std::string calibration_key;
};
enum class FrameIssue
{
  none, empty_image, duplicate_frame, out_of_order_frame, stream_changed,
  missing_clock_mapping, unverified_alignment, pose_unavailable, stale_pose,
  invalid_quaternion, calibration_mismatch, deadline_exceeded
};
struct FrameEligibility
{
  // 可全图检测不代表可以 PnP/EKF 更新；禁止把回全图当作修好了姿态。
  // 这里只授予时间/帧资格；测量更新和裁剪还必须通过各自几何与数值检查。
  bool allow_detection = false, allow_state_update = false, allow_predictive_crop = false;
  FrameIssue detection_issue = FrameIssue::none;
  FrameIssue update_issue = FrameIssue::none;
  FrameIssue crop_issue = FrameIssue::none;
};
struct ArmorPose
{
  std::size_t model_index = 0;
  std::array<double, 3> center_world_m{};
  double yaw_rad = 0;
};
}  // namespace auto_aim::core
#endif
