// M02 主责验收：g1_time_mapping_signs
//
// 测试计划原文：
//   "camera_rx=100ms, dc=8ms, di=3ms -> image92/query95；
//    已映射曝光不再减 dc；未知证据不升格 verified"
//
// 期望值全部来自**手算**（92 / 95），不由被测实现生成。

#include <chrono>
#include <cmath>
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
using auto_aim::core::Seconds;
using auto_aim::core::TimePoint;

// 以 origin 为 0 点，按毫秒构造时间点。
TimePoint ms_from(TimePoint origin, double ms)
{
  return origin + std::chrono::duration_cast<Clock::duration>(
                    std::chrono::duration<double, std::milli>(ms));
}

double ms_between(TimePoint later, TimePoint earlier)
{
  return std::chrono::duration<double, std::milli>(later - earlier).count();
}

}  // namespace

int main()
{
  using auto_aim::core::TimestampMeaning;
  using auto_aim::core::TimePolicy;

  const TimePoint origin{};
  const TimePoint camera_rx = ms_from(origin, 100.0);  // 接收时刻 100ms

  auto_aim::core::TimingCalibration cal;
  cal.camera_receive_minus_exposure = Seconds{0.008};  // dc = 8ms
  cal.imu_receive_minus_sample = Seconds{0.003};       // di = 3ms
  cal.evidence_key = "calib-2026-12-02";

  // -------------------------------------------------------------------
  // 1. 核心映射：camera_rx=100, dc=8 -> image=92, query=95
  // -------------------------------------------------------------------
  std::printf("1) the documented 100/8/3ms case gives 92/95ms\n");
  {
    const auto timing = auto_aim::core::make_frame_timing(
      camera_rx, camera_rx, TimestampMeaning::host_sdk_return, cal);

    check(
      timing.meaning == TimestampMeaning::exposure_aligned,
      "with dc evidence the timing must become exposure_aligned");

    const double image_ms = ms_between(timing.image_time, origin);
    check(
      std::abs(image_ms - 92.0) < 1e-9,
      "image_time must be camera_rx - dc = 92ms, got " + std::to_string(image_ms) + "ms");

    const auto query =
      auto_aim::core::make_imu_query(timing, cal, TimePolicy::require_verified);
    check(query.has_value(), "a verified query must be produced when dc and di are both known");

    if (query.has_value()) {
      const double query_ms = ms_between(query->imu_host_query_time, origin);
      check(
        std::abs(query_ms - 95.0) < 1e-9,
        "imu query must be image + di = 95ms, got " + std::to_string(query_ms) + "ms");
      check(
        query->image_reference_time == timing.image_time,
        "query must carry image_reference_time = image_time");
    }
  }

  // -------------------------------------------------------------------
  // 2. 符号方向：dc/di 为正表示"接收晚于"，绝不能反向
  // -------------------------------------------------------------------
  std::printf("2) sign convention: receive is later than exposure/sample\n");
  {
    // dc 为正 -> image 早于 rx。
    const auto timing = auto_aim::core::make_frame_timing(
      camera_rx, camera_rx, TimestampMeaning::host_sdk_return, cal);
    check(
      timing.image_time < camera_rx,
      "positive dc must place image_time BEFORE host_receive_time");

    // di 为正 -> query 晚于 image（回到接收轴）。
    const auto query =
      auto_aim::core::make_imu_query(timing, cal, TimePolicy::require_verified);
    check(query.has_value(), "query available");
    if (query.has_value()) {
      check(
        query->imu_host_query_time > timing.image_time,
        "positive di must place the imu query AFTER image_reference_time");

      // 且 query 必须落在 image 与 camera_rx 之间（95 在 92 与 100 之间）。
      check(
        query->imu_host_query_time > timing.image_time &&
          query->imu_host_query_time < camera_rx,
        "query (95ms) must lie strictly between image (92ms) and rx (100ms)");
    }
  }

  // -------------------------------------------------------------------
  // 3. 已映射曝光**不再减 dc**（防止重复扣减）
  // -------------------------------------------------------------------
  std::printf("3) already exposure-aligned timestamps must not subtract dc again\n");
  {
    const TimePoint exposure = ms_from(origin, 92.0);
    const auto timing = auto_aim::core::make_frame_timing(
      exposure, camera_rx, TimestampMeaning::exposure_aligned, cal);

    check(
      timing.image_time == exposure,
      "an exposure_aligned timestamp must be used as-is (no second dc subtraction)");
    check(
      timing.meaning == TimestampMeaning::exposure_aligned,
      "meaning must stay exposure_aligned");
  }

  // -------------------------------------------------------------------
  // 4. 无证据：保持 unknown/legacy，不升格 verified
  // -------------------------------------------------------------------
  std::printf("4) without evidence the meaning must not be upgraded\n");
  {
    auto_aim::core::TimingCalibration empty_cal;  // 全空

    const auto timing = auto_aim::core::make_frame_timing(
      camera_rx, camera_rx, TimestampMeaning::unknown, empty_cal);
    check(
      timing.meaning == TimestampMeaning::unknown,
      "without dc evidence the meaning must remain unknown");
    check(
      timing.image_time == camera_rx,
      "without evidence the original timestamp must be preserved, not adjusted by a guessed dc");
    check(!timing.image_time_error_bound.has_value(), "no evidence means no error bound claim");

    // 严格策略下不得产出 query。
    const auto strict_query =
      auto_aim::core::make_imu_query(timing, empty_cal, TimePolicy::require_verified);
    check(
      !strict_query.has_value(),
      "require_verified must refuse to build a query without mapping evidence");

    // 兼容策略下允许，但必须如实标记残余误差（此处无证据 -> 空界限）。
    const auto compat_query = auto_aim::core::make_imu_query(
      timing, empty_cal, TimePolicy::bounded_receive_time_compatibility);
    check(
      compat_query.has_value(),
      "bounded_receive_time_compatibility may degrade, but must be explicit");
    if (compat_query.has_value()) {
      check(
        compat_query->imu_host_query_time == timing.image_time,
        "without di the compat query uses image_time on the receive axis");
    }
  }

  // -------------------------------------------------------------------
  // 5. 只有 dc 没有 di：严格策略拒绝，兼容策略退化
  // -------------------------------------------------------------------
  std::printf("5) dc without di: strict refuses, compat degrades explicitly\n");
  {
    auto_aim::core::TimingCalibration partial;
    partial.camera_receive_minus_exposure = Seconds{0.008};
    partial.evidence_key = "calib-dc-only";

    const auto timing = auto_aim::core::make_frame_timing(
      camera_rx, camera_rx, TimestampMeaning::host_sdk_return, partial);
    check(
      timing.meaning == TimestampMeaning::exposure_aligned,
      "dc alone is enough to map the exposure time");

    check(
      !auto_aim::core::make_imu_query(timing, partial, TimePolicy::require_verified).has_value(),
      "require_verified must refuse when di is unknown");

    const auto compat =
      auto_aim::core::make_imu_query(timing, partial, TimePolicy::bounded_receive_time_compatibility);
    check(compat.has_value(), "compat policy yields a query");
    if (compat.has_value()) {
      check(
        compat->imu_host_query_time == timing.image_time,
        "without di, compat query degenerates to image_time (no fake di offset)");
    }
  }

  // -------------------------------------------------------------------
  // 6. make_aligned_pose 的质量分级：插值成功不等于 verified
  // -------------------------------------------------------------------
  std::printf("6) successful interpolation does not imply verified quality\n");
  {
    io::ImuAlignment alignment;
    alignment.q = Eigen::Quaterniond(1, 0, 0, 0);
    alignment.requested_time = ms_from(origin, 95.0);
    alignment.host_receive_before = ms_from(origin, 94.0);
    alignment.host_receive_after = ms_from(origin, 96.0);
    alignment.bracketed = true;

    // (a) 无标定证据键、无误差界 -> legacy_unverified（不得是 verified）。
    {
      auto_aim::core::ImuQuery q;
      q.image_reference_time = ms_from(origin, 92.0);
      q.imu_host_query_time = ms_from(origin, 95.0);
      auto_aim::core::TimingCalibration no_evidence;

      const auto pose = auto_aim::core::make_aligned_pose(&alignment, q, no_evidence);
      check(
        pose.quality == auto_aim::core::PoseQuality::legacy_unverified,
        "interpolated pose without error bounds must be legacy_unverified, NOT verified");
    }

    // (b) 有误差界但无证据键 -> bounded。
    {
      auto_aim::core::ImuQuery q;
      q.image_reference_time = ms_from(origin, 92.0);
      q.imu_host_query_time = ms_from(origin, 95.0);
      q.residual_time_error_bound = Seconds{0.002};
      auto_aim::core::TimingCalibration no_key;
      no_key.image_time_error_bound = Seconds{0.001};
      no_key.imu_time_error_bound = Seconds{0.001};

      const auto pose = auto_aim::core::make_aligned_pose(&alignment, q, no_key);
      check(
        pose.quality == auto_aim::core::PoseQuality::bounded,
        "a pose with a bound but no calibration key must be bounded, not verified");
    }

    // (c) 有误差界且有证据键 -> verified。
    {
      auto_aim::core::ImuQuery q;
      q.image_reference_time = ms_from(origin, 92.0);
      q.imu_host_query_time = ms_from(origin, 95.0);
      q.residual_time_error_bound = Seconds{0.002};
      auto_aim::core::TimingCalibration with_key;
      with_key.evidence_key = "calib-2026-12-02";
      with_key.imu_receive_minus_sample = Seconds{0.003};
      with_key.image_time_error_bound = Seconds{0.001};
      with_key.imu_time_error_bound = Seconds{0.001};

      const auto pose = auto_aim::core::make_aligned_pose(&alignment, q, with_key);
      check(
        pose.quality == auto_aim::core::PoseQuality::verified,
        "bound plus calibration key may be verified");
    }

    // (d) 未包围 -> unavailable，即使四元数合法。
    {
      alignment.bracketed = false;
      auto_aim::core::ImuQuery q;
      q.residual_time_error_bound = Seconds{0.002};
      auto_aim::core::TimingCalibration with_key;
      with_key.evidence_key = "k";

      const auto pose = auto_aim::core::make_aligned_pose(&alignment, q, with_key);
      check(
        pose.quality == auto_aim::core::PoseQuality::unavailable,
        "an unbracketed alignment must be unavailable regardless of the quaternion");
      alignment.bracketed = true;
    }

    // (e) nullptr -> unavailable，且四元数保持单位阵（不伪造姿态）。
    {
      auto_aim::core::ImuQuery q;
      const auto pose = auto_aim::core::make_aligned_pose(nullptr, q, cal);
      check(
        pose.quality == auto_aim::core::PoseQuality::unavailable,
        "null alignment must be unavailable");
      check(
        pose.q_imubody_to_imuabs_wxyz[0] == 1.0 && pose.q_imubody_to_imuabs_wxyz[1] == 0.0,
        "null alignment must leave an identity quaternion, not a fabricated pose");
    }
  }

  // -------------------------------------------------------------------
  // 7. 四元数单位化：CAN 量化后的非单位输入必须被归一
  // -------------------------------------------------------------------
  std::printf("7) non-unit quaternions must be normalized\n");
  {
    io::ImuAlignment alignment;
    // 长度为 2 的四元数（(1,0,0,0)*2）。
    alignment.q = Eigen::Quaterniond(2.0, 0.0, 0.0, 0.0);
    alignment.host_receive_before = ms_from(origin, 94.0);
    alignment.host_receive_after = ms_from(origin, 96.0);
    alignment.bracketed = true;
    alignment.requested_time = ms_from(origin, 95.0);

    auto_aim::core::ImuQuery q;
    q.imu_host_query_time = alignment.requested_time;
    q.image_reference_time = ms_from(origin, 92.0);
    q.residual_time_error_bound = Seconds{0.001};
    auto_aim::core::TimingCalibration with_key;
    with_key.evidence_key = "k";

    const auto pose = auto_aim::core::make_aligned_pose(&alignment, q, with_key);
    check(pose.quality != auto_aim::core::PoseQuality::unavailable, "valid bracket must reach quaternion normalization");
    const auto & out = pose.q_imubody_to_imuabs_wxyz;
    const double norm = std::sqrt(out[0] * out[0] + out[1] * out[1] + out[2] * out[2] + out[3] * out[3]);
    check(
      std::abs(norm - 1.0) < 1e-9,
      "the exported quaternion must be unit norm, got " + std::to_string(norm));
  }

  std::printf("m02_time_mapping: %d checks, %d failures\n", g_checks, g_failures);
  return g_failures == 0 ? 0 : 1;
}
