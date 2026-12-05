#ifndef IO__POSE_HISTORY_HPP
#define IO__POSE_HISTORY_HPP
#include <memory>
#include "tasks/auto_aim/core/frame.hpp"
#include "io/imu_alignment.hpp"

namespace io
{
struct TimedImuSample
{
  std::array<double, 4> q_wxyz{1, 0, 0, 0};
  auto_aim::core::TimePoint host_receive_time{};
  std::optional<auto_aim::core::TimePoint> mapped_sample_time;
  std::string clock_mapping_key;
};
enum class HistoryIssue { none, empty, duplicate_time, out_of_order, invalid_quaternion, no_bracket, timeout };
struct ImuHistoryResult
{
  std::optional<TimedImuSample> before, after;
  HistoryIssue reason = HistoryIssue::empty;
};
// [M02] 纯插值原语：给定包围样本与查询时刻，返回插值四元数与对齐元数据。
//
// 为什么单独成函数：CBoard::imu_at_with_metadata 依赖 <linux/can.h>，
// 无法在非 Linux 主机编译测试。插值逻辑本身与 CAN 无关，
// 抽成自由函数后可在任意平台用真实代码测试，CBoard 只负责取样本。
//
// 语义：
//   - 无包围/重复时间/负区间 -> 返回 nullopt（不猜姿态）；
//   - 四元数单位化并走最短路径（slerp 默认取最短弧，这里显式保证）；
//   - 坐标方向：sample.q 表示 imubody -> imuabs，输出沿用同一方向。
std::optional<ImuAlignment> interpolate_pose(
  const TimedImuSample & before, const TimedImuSample & after,
  auto_aim::core::TimePoint query_time);

// G1：有限时长/容量的时间历史；查询不消费样本。不要复用相机 latest-frame 策略。
class ImuHistory
{
public:
  ImuHistory(std::size_t max_samples, auto_aim::core::Seconds max_duration);
  ~ImuHistory();
  ImuHistory(const ImuHistory &) = delete;
  ImuHistory & operator=(const ImuHistory &) = delete;
  HistoryIssue append(const TimedImuSample & sample);
  ImuHistoryResult bracket_until(
    auto_aim::core::TimePoint query_time, auto_aim::core::TimePoint deadline) const;
private:
  struct State;
  std::unique_ptr<State> state_;
};
}  // namespace io
#endif
