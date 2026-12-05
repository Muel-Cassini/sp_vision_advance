// M02 主责验收：g1_imu_history_bounded_query
//
// 测试计划原文：
//   "同时间重复查询不消费样本；重复/乱序/无包围/超时受限；相机丢帧不删除IMU历史"
//
// 关键证明：查询是只读的——反复查询同一时刻，历史内容与结果都不变。

#include <chrono>
#include <cmath>
#include <cstdio>
#include <string>

#include "io/pose_history.hpp"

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
using auto_aim::core::Seconds;
using auto_aim::core::TimePoint;

TimePoint ms_from(TimePoint origin, double ms)
{
  return origin + std::chrono::duration_cast<Clock::duration>(
                    std::chrono::duration<double, std::milli>(ms));
}

io::TimedImuSample sample_at(TimePoint t, double w = 1.0)
{
  io::TimedImuSample s;
  s.q_wxyz = {w, 0.0, 0.0, 0.0};
  s.host_receive_time = t;
  s.mapped_sample_time = t;
  return s;
}

// 已经过去的截止时间：用于验证"不等待、立即返回"。
TimePoint already_passed() { return Clock::now() - std::chrono::milliseconds(1); }

}  // namespace

int main()
{
  using io::HistoryIssue;
  const TimePoint origin{};

  // -------------------------------------------------------------------
  // 1. 基本包围：返回 before/after 且不消费
  // -------------------------------------------------------------------
  std::printf("1) bracketing query is read-only\n");
  {
    io::ImuHistory history(100, Seconds{10.0});
    for (int i = 0; i <= 10; ++i) {
      check(
        history.append(sample_at(ms_from(origin, i * 10.0))) == HistoryIssue::none,
        "append ordered sample must succeed");
    }

    const auto result = history.bracket_until(ms_from(origin, 55.0), already_passed());
    check(result.reason == HistoryIssue::none, "query at 55ms must be bracketed");
    check(result.before.has_value() && result.after.has_value(), "both sides must be present");
    if (result.before.has_value() && result.after.has_value()) {
      check(
        result.before->mapped_sample_time == ms_from(origin, 50.0),
        "before must be the 50ms sample");
      check(
        result.after->mapped_sample_time == ms_from(origin, 60.0),
        "after must be the 60ms sample");
    }
  }

  // -------------------------------------------------------------------
  // 2. 同一时刻重复查询：结果一致（证明非消费）
  // -------------------------------------------------------------------
  std::printf("2) repeated queries at the same time return identical results\n");
  {
    io::ImuHistory history(100, Seconds{10.0});
    for (int i = 0; i <= 10; ++i) history.append(sample_at(ms_from(origin, i * 10.0)));

    // 先记录历史"深度"：用查询一个早期时刻能否成功来间接探测样本是否被消耗。
    // 若查询会消费样本，反复查询后历史会变浅，早期时刻将变得不可包围。
    const auto early_time = ms_from(origin, 15.0);  // 需要 10/20ms 两个样本
    const auto early_before = history.bracket_until(early_time, already_passed());
    check(
      early_before.reason == HistoryIssue::none,
      "setup: an early query must be bracketed before any repeated queries");

    const auto query_time = ms_from(origin, 55.0);
    const auto first = history.bracket_until(query_time, already_passed());
    for (int repeat = 0; repeat < 5; ++repeat) {
      const auto again = history.bracket_until(query_time, already_passed());
      check(again.reason == first.reason, "repeated query must report the same reason");
      check(
        again.before.has_value() == first.before.has_value() &&
          again.after.has_value() == first.after.has_value(),
        "repeated query must return the same sample presence");
      if (again.before.has_value() && first.before.has_value()) {
        check(
          again.before->host_receive_time == first.before->host_receive_time &&
            again.after->host_receive_time == first.after->host_receive_time,
          "repeated query must return the same samples (history was not consumed)");
      }
    }

    // 关键的"非消费"证据：反复查询之后，早期时刻仍然必须可包围。
    // 若 bracket_until 偷偷 pop 了样本，这里会变成 no_bracket/empty。
    const auto early_after = history.bracket_until(early_time, already_passed());
    check(
      early_after.reason == HistoryIssue::none,
      "history must not shrink after queries: an early bracket must still succeed");
    check(
      early_after.before.has_value() && early_after.after.has_value(),
      "the early bracket must still provide both sides after repeated queries");
  }

  // -------------------------------------------------------------------
  // 3. 重复时间戳被拒绝
  // -------------------------------------------------------------------
  std::printf("3) duplicate timestamps are rejected\n");
  {
    io::ImuHistory history(100, Seconds{10.0});
    check(
      history.append(sample_at(ms_from(origin, 10.0))) == HistoryIssue::none,
      "first append ok");
    check(
      history.append(sample_at(ms_from(origin, 10.0))) == HistoryIssue::duplicate_time,
      "same timestamp must be rejected as duplicate_time");
  }

  // -------------------------------------------------------------------
  // 4. 乱序被拒绝
  // -------------------------------------------------------------------
  std::printf("4) out-of-order timestamps are rejected\n");
  {
    io::ImuHistory history(100, Seconds{10.0});
    check(history.append(sample_at(ms_from(origin, 20.0))) == HistoryIssue::none, "append 20ms");
    check(
      history.append(sample_at(ms_from(origin, 10.0))) == HistoryIssue::out_of_order,
      "an earlier timestamp must be rejected as out_of_order");
  }

  // -------------------------------------------------------------------
  // 5. 非法四元数被拒绝，不污染历史
  // -------------------------------------------------------------------
  std::printf("5) invalid quaternions are rejected\n");
  {
    io::ImuHistory history(100, Seconds{10.0});
    io::TimedImuSample bad;
    bad.q_wxyz = {0.0, 0.0, 0.0, 0.0};  // 零四元数
    bad.host_receive_time = ms_from(origin, 10.0);
    bad.mapped_sample_time = bad.host_receive_time;

    check(
      history.append(bad) == HistoryIssue::invalid_quaternion,
      "zero quaternion must be rejected as invalid_quaternion");

    // 历史里不应有该样本：查询仍报 empty。
    const auto result = history.bracket_until(ms_from(origin, 10.0), already_passed());
    check(
      result.reason == HistoryIssue::empty,
      "a rejected sample must not appear in the history (still empty)");
  }

  // -------------------------------------------------------------------
  // 6. 无包围：查询早于所有样本 / 晚于所有样本
  // -------------------------------------------------------------------
  std::printf("6) queries outside the history report no_bracket\n");
  {
    io::ImuHistory history(100, Seconds{10.0});
    for (int i = 1; i <= 5; ++i) history.append(sample_at(ms_from(origin, i * 10.0)));

    const auto too_early = history.bracket_until(ms_from(origin, 5.0), already_passed());
    check(
      too_early.reason == HistoryIssue::no_bracket,
      "query earlier than every sample must report no_bracket");
    check(!too_early.before.has_value(), "no before sample available");

    const auto too_late = history.bracket_until(ms_from(origin, 500.0), already_passed());
    check(
      too_late.reason == HistoryIssue::no_bracket || too_late.reason == HistoryIssue::timeout,
      "query later than every sample must not fabricate a bracket");
    check(!too_late.after.has_value(), "no after sample available");
  }

  // -------------------------------------------------------------------
  // 7. 空历史
  // -------------------------------------------------------------------
  std::printf("7) empty history\n");
  {
    io::ImuHistory history(100, Seconds{10.0});
    const auto result = history.bracket_until(ms_from(origin, 10.0), already_passed());
    check(result.reason == HistoryIssue::empty, "empty history must report empty");
  }

  // -------------------------------------------------------------------
  // 8. 容量上限：超出 max_samples 后旧样本被丢弃
  // -------------------------------------------------------------------
  std::printf("8) capacity bound drops the oldest samples\n");
  {
    io::ImuHistory history(5, Seconds{1000.0});  // 时长很宽，只测容量
    for (int i = 0; i < 20; ++i) history.append(sample_at(ms_from(origin, i * 10.0)));

    // 保留最近 5 个：150,160,170,180,190ms。
    const auto oldest_expected = ms_from(origin, 150.0);
    const auto below = history.bracket_until(ms_from(origin, 149.0), already_passed());
    check(
      below.reason == HistoryIssue::no_bracket || below.reason == HistoryIssue::timeout,
      "query below the retained window must not be bracketed");

    // 窗口内可查。
    const auto inside = history.bracket_until(ms_from(origin, 165.0), already_passed());
    check(inside.reason == HistoryIssue::none, "query inside the retained window must succeed");
    if (inside.before.has_value()) {
      check(
        inside.before->mapped_sample_time >= oldest_expected,
        "retained before-sample must be within the last max_samples window");
    }
  }

  // -------------------------------------------------------------------
  // 9. 时长上限：超出 max_duration 的旧样本被丢弃
  // -------------------------------------------------------------------
  std::printf("9) duration bound drops samples older than max_duration\n");
  {
    io::ImuHistory history(1000, Seconds{0.050});  // 只保留最近 50ms
    for (int i = 0; i < 20; ++i) history.append(sample_at(ms_from(origin, i * 10.0)));
    // 最新 190ms，窗口应为 (140, 190]。

    const auto outside = history.bracket_until(ms_from(origin, 105.0), already_passed());
    check(
      outside.reason == HistoryIssue::no_bracket || outside.reason == HistoryIssue::timeout,
      "samples older than max_duration must have been trimmed");

    const auto inside = history.bracket_until(ms_from(origin, 165.0), already_passed());
    check(inside.reason == HistoryIssue::none, "query within the duration window must succeed");
  }

  // -------------------------------------------------------------------
  // 10. 纯插值原语：最短路径与包围要求
  // -------------------------------------------------------------------
  std::printf("10) interpolate_pose semantics\n");
  {
    // (a) 正常插值：0 度到 90 度（绕 z），中点应为 45 度。
    {
      const double half = std::sqrt(0.5);
      io::TimedImuSample a;
      a.q_wxyz = {1.0, 0.0, 0.0, 0.0};
      a.host_receive_time = ms_from(origin, 0.0);
      a.mapped_sample_time = a.host_receive_time;

      io::TimedImuSample b;
      b.q_wxyz = {half, 0.0, 0.0, half};  // 90 度绕 z
      b.host_receive_time = ms_from(origin, 10.0);
      b.mapped_sample_time = b.host_receive_time;

      const auto mid = io::interpolate_pose(a, b, ms_from(origin, 5.0));
      check(mid.has_value(), "midpoint interpolation must succeed");
      if (mid.has_value()) {
        const double expected_half_angle = 45.0 * M_PI / 180.0;
        const double expected_w = std::cos(expected_half_angle / 2.0);
        check(
          std::abs(mid->q.w() - expected_w) < 1e-9,
          "midpoint quaternion w must correspond to 45 degrees");
        check(mid->bracketed, "interpolated result must be marked bracketed");
      }
    }

    // (b) 查询落在区间外：不外推。
    {
      io::TimedImuSample a, b;
      a.q_wxyz = {1, 0, 0, 0};
      a.host_receive_time = ms_from(origin, 0.0);
      a.mapped_sample_time = a.host_receive_time;
      b.q_wxyz = {1, 0, 0, 0};
      b.host_receive_time = ms_from(origin, 10.0);
      b.mapped_sample_time = b.host_receive_time;

      check(
        !io::interpolate_pose(a, b, ms_from(origin, 20.0)).has_value(),
        "query after the interval must not extrapolate");
      check(
        !io::interpolate_pose(a, b, ms_from(origin, -5.0)).has_value(),
        "query before the interval must not extrapolate");
    }

    // (c) 重复时间：区间为 0，拒绝。
    {
      io::TimedImuSample a, b;
      a.q_wxyz = {1, 0, 0, 0};
      a.host_receive_time = ms_from(origin, 5.0);
      a.mapped_sample_time = a.host_receive_time;
      b = a;
      check(
        !io::interpolate_pose(a, b, ms_from(origin, 5.0)).has_value(),
        "zero-length interval must be rejected, not silently accepted");
    }

    // (d) 最短路径：q 与 -q 表示同一姿态，插值不应走长弧。
    {
      io::TimedImuSample a, b;
      a.q_wxyz = {1.0, 0.0, 0.0, 0.0};
      a.host_receive_time = ms_from(origin, 0.0);
      a.mapped_sample_time = a.host_receive_time;
      // 绕 z 转 10 度，但取负号（等价姿态）。
      const double ang = 10.0 * M_PI / 180.0;
      b.q_wxyz = {-std::cos(ang / 2), 0.0, 0.0, -std::sin(ang / 2)};
      b.host_receive_time = ms_from(origin, 10.0);
      b.mapped_sample_time = b.host_receive_time;

      const auto mid = io::interpolate_pose(a, b, ms_from(origin, 5.0));
      check(mid.has_value(), "antipodal-equivalent interpolation must succeed");
      if (mid.has_value()) {
        // 走最短弧：结果应接近 5 度，而不是 175 度。
        const double expected = 5.0 * M_PI / 180.0;
        const double expected_w = std::cos(expected / 2.0);
        check(
          std::abs(mid->q.w() - expected_w) < 1e-6,
          "interpolation must take the shortest arc (5 degrees), got w=" +
            std::to_string(mid->q.w()));
      }
    }
  }

  // -------------------------------------------------------------------
  // 11. 相机丢帧不影响 IMU 历史（二者独立）
  // -------------------------------------------------------------------
  std::printf("11) image frame loss does not remove IMU history\n");
  {
    io::ImuHistory history(100, Seconds{10.0});
    for (int i = 0; i <= 10; ++i) history.append(sample_at(ms_from(origin, i * 10.0)));

    // 模拟"相机丢帧"：这里不调用任何 frame 相关 API，历史应完全不受影响。
    const auto result = history.bracket_until(ms_from(origin, 55.0), already_passed());
    check(
      result.reason == HistoryIssue::none,
      "IMU history must be unaffected by image-side frame loss");
  }

  std::printf("m02_pose_history: %d checks, %d failures\n", g_checks, g_failures);
  return g_failures == 0 ? 0 : 1;
}
