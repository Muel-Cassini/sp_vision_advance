// M02 实现：非消费式、有界 IMU 时间历史。
//
// 契约依据：
//   提示词 2：查询**不消费**样本，重复查询结果一致；保留有界时间历史；
//             处理重复/乱序/无包围/超时；**不能套用相机的 latest 策略**。
//   契约 4：不把 CAN 接收时刻称作设备采样时刻。
//
// 与 LatestFrameMailbox 的关键区别：
//   相机要"最新"，所以旧帧被替换丢弃；IMU 要"任意过去时刻的包围"，
//   所以必须保留一段历史，且查询是只读的。

#include "pose_history.hpp"

#include <algorithm>
#include <cmath>
#include <deque>
#include <mutex>
#include <thread>

namespace io
{
namespace
{

// 用于排序/比较的有效时间：已映射则用映射时间，否则用接收时间。
auto_aim::core::TimePoint effective_time(const TimedImuSample & sample)
{
  return sample.mapped_sample_time.value_or(sample.host_receive_time);
}

bool quaternion_is_usable(const std::array<double, 4> & q)
{
  const double norm2 = q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3];
  return std::isfinite(norm2) && norm2 > 1e-6;
}

}  // namespace

std::optional<ImuAlignment> interpolate_pose(
  const TimedImuSample & before, const TimedImuSample & after,
  auto_aim::core::TimePoint query_time)
{
  const auto t_a = effective_time(before);
  const auto t_b = effective_time(after);

  // 重复时间：区间长度为 0，无法定义插值权重（不返回"恰好等于某样本"的假成功，
  // 否则会让调用方误以为完成了按时刻对齐）。
  if (t_b == t_a) return std::nullopt;

  // 负区间：样本顺序被破坏，明确失败而不是用负 k 外推。
  if (t_b < t_a) return std::nullopt;

  // 查询时刻必须落在区间内（含端点）。不做外推——外推姿态没有证据支持。
  if (query_time < t_a || query_time > t_b) return std::nullopt;

  if (!quaternion_is_usable(before.q_wxyz) || !quaternion_is_usable(after.q_wxyz)) {
    return std::nullopt;
  }

  const double span = std::chrono::duration<double>(t_b - t_a).count();
  const double offset = std::chrono::duration<double>(query_time - t_a).count();
  const double k = std::clamp(offset / span, 0.0, 1.0);

  // 单位化后插值：CAN 量化为 1e-4，原始四元数不是严格单位。
  const Eigen::Quaterniond q_a(before.q_wxyz[0], before.q_wxyz[1], before.q_wxyz[2],
                               before.q_wxyz[3]);
  const Eigen::Quaterniond q_b(after.q_wxyz[0], after.q_wxyz[1], after.q_wxyz[2],
                               after.q_wxyz[3]);

  // 最短路径：若两点积为负，翻转其中一个以走劣弧（等价结果，但避免长弧旋转）。
  const Eigen::Quaterniond a = q_a.normalized();
  Eigen::Quaterniond b = q_b.normalized();
  if (a.dot(b) < 0.0) {
    b.coeffs() = -b.coeffs();
  }

  Eigen::Quaterniond q = a.slerp(k, b);
  q.normalize();

  ImuAlignment alignment;
  alignment.q = q;
  alignment.requested_time = query_time;
  alignment.host_receive_before = before.host_receive_time;
  alignment.host_receive_after = after.host_receive_time;
  alignment.bracketed = true;
  return alignment;
}

struct ImuHistory::State
{
  std::size_t max_samples;
  auto_aim::core::Seconds max_duration;
  std::deque<TimedImuSample> samples;  // 按有效时间升序
  mutable std::mutex mutex;

  State(std::size_t max_samples_, auto_aim::core::Seconds max_duration_)
  : max_samples(max_samples_), max_duration(max_duration_)
  {
  }

  // 按时间裁剪：既限容量也限时长（两个上限都要生效）。
  void trim()
  {
    while (samples.size() > max_samples) samples.pop_front();
    if (samples.empty()) return;

    // 以最新样本为基准，向前保留 max_duration。
    const auto newest = effective_time(samples.back());
    while (samples.size() > 1) {
      const auto oldest = effective_time(samples.front());
      if (newest - oldest <= std::chrono::duration_cast<auto_aim::core::Clock::duration>(
                                max_duration)) {
        break;
      }
      samples.pop_front();
    }
  }
};

ImuHistory::ImuHistory(std::size_t max_samples, auto_aim::core::Seconds max_duration)
: state_(std::make_unique<State>(max_samples, max_duration))
{
}

ImuHistory::~ImuHistory() = default;

HistoryIssue ImuHistory::append(const TimedImuSample & sample)
{
  std::lock_guard<std::mutex> lock(state_->mutex);

  // 四元数非法：拒绝入库，避免污染历史后又被查询到。
  if (!quaternion_is_usable(sample.q_wxyz)) return HistoryIssue::invalid_quaternion;

  const auto t = effective_time(sample);

  // 重复时间：同一时刻重复上报，拒绝重复样本（不静默覆盖，便于上游发现）。
  for (const auto & existing : state_->samples) {
    if (effective_time(existing) == t) return HistoryIssue::duplicate_time;
  }

  // 乱序：早于已有最新样本的时间戳入库会破坏"升序"前提。
  // 这里明确拒绝而不是插入重排——重排会掩盖上游的时间戳问题。
  if (!state_->samples.empty() && t < effective_time(state_->samples.back())) {
    return HistoryIssue::out_of_order;
  }

  state_->samples.push_back(sample);
  state_->trim();
  return HistoryIssue::none;
}

ImuHistoryResult ImuHistory::bracket_until(
  auto_aim::core::TimePoint query_time, auto_aim::core::TimePoint deadline) const
{
  ImuHistoryResult result;

  // 只读快照：在锁内拷出视图，锁外查询与等待，
  // 保证**查询不消费样本**，重复调用得到相同结果。
  std::deque<TimedImuSample> view;
  {
    std::lock_guard<std::mutex> lock(state_->mutex);
    view = state_->samples;
  }

  // 三态查询：
  //   satisfied  —— 已包围，可返回；
  //   impossible —— 不可能再满足（查询不晚于最早样本；样本按时间升序追加，
  //                 不会有"更早的样本"在未来到达）；
  //   pending    —— 查询晚于全部样本，新样本到达后可能满足，值得有限等待。
  enum class BracketState { satisfied, impossible, pending };

  const auto find_bracket = [&view, query_time](ImuHistoryResult & r) -> BracketState {
    r = ImuHistoryResult{};
    if (view.empty()) {
      r.reason = HistoryIssue::empty;
      return BracketState::pending;  // 空历史：等第一个样本
    }

    for (std::size_t i = 0; i < view.size(); ++i) {
      const auto t = effective_time(view[i]);
      if (t >= query_time) {
        r.after = view[i];
        if (i == 0) {
          // 查询不晚于最早样本：没有 before，且不会有更早样本到来。
          r.reason = HistoryIssue::no_bracket;
          return BracketState::impossible;
        }
        r.before = view[i - 1];
        r.reason = HistoryIssue::none;
        return BracketState::satisfied;
      }
    }

    // 全部样本早于查询时刻：没有 after，但新样本可能使其满足。
    r.reason = HistoryIssue::no_bracket;
    return BracketState::pending;
  };

  BracketState state = find_bracket(result);

  // 已满足或确定不可能：立即返回，不空等。
  if (state == BracketState::satisfied || state == BracketState::impossible) return result;

  // 有限等待：新样本可能在截止前到达。
  // 用轮询而非条件变量：append 与查询共用 State 的互斥量，且 State 无独立 cv。
  // 间隔 1ms、总时长受 deadline 约束，避免忙等。
  const auto poll_interval = std::chrono::milliseconds(1);
  while (auto_aim::core::Clock::now() < deadline) {
    std::this_thread::sleep_for(poll_interval);

    {
      std::lock_guard<std::mutex> lock(state_->mutex);
      view = state_->samples;
    }

    state = find_bracket(result);
    if (state == BracketState::satisfied || state == BracketState::impossible) return result;
  }

  // 截止仍无包围：明确报超时（空历史保留 empty 更精确）。
  if (view.empty()) {
    result.reason = HistoryIssue::empty;
    return result;
  }
  result.reason = HistoryIssue::timeout;
  return result;
}

}  // namespace io
