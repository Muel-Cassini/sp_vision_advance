// M01 主责验收：g0_initialization_snapshot_value
//
// 必须证明：
//   - 快照是**独立的值**，修改快照不回头影响 Target；
//   - 未初始化/重置后不导出状态，不靠 isinit 字段猜测；
//   - 元数据（帧/代次/revision/观测时间）来自账本；
//   - 请求新标定/几何不能覆盖旧来源使其"看似兼容"。

#include <chrono>
#include <cstdio>
#include <string>

#include "tasks/auto_aim/core/estimate.hpp"
#include "tasks/auto_aim/core/transaction.hpp"
#include "tasks/auto_aim/target.hpp"

namespace auto_aim
{
struct TargetTransactionProbe;
}

namespace auto_aim
{
struct TargetTransactionProbe
{
  static core::CommitReceipt commit_initial(Target & t, const observation::InitializationCandidate & c)
  {
    return t.commit_initial_estimate(c);
  }
  static core::CommitReceipt reset(Target & t, const core::FrameCommitContext & ctx)
  {
    return t.reset_corrected_estimate(ctx);
  }
};
}  // namespace auto_aim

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

auto_aim::observation::InitializationCandidate candidate_for(
  auto_aim::core::FrameKey key, auto_aim::core::TimePoint t, std::uint64_t expected_gen)
{
  auto_aim::observation::InitializationCandidate c;
  c.transaction.kind = auto_aim::core::CommitKind::initialization;
  c.transaction.key = key;
  c.transaction.image_time = t;
  c.transaction.expected.state_revision = 0;
  c.transaction.expected.target_generation = expected_gen;
  c.transaction.calibration_key = "cal-v1";
  c.transaction.geometry_catalog_revision = "geo-v1";

  auto & s = c.estimate;
  s.initialization = auto_aim::core::Initialization::valid;
  s.model.rules.kind = auto_aim::core::ModelKind::normal;
  s.model.armor_count = 4;
  s.model.armor_name = "three";
  s.model.geometry_catalog_revision = "geo-v1";
  const double values[11] = {1.0, 0.0, 2.0, 0.0, 0.5, 0.0, 0.2, 0.0, 0.25, 0.03, -0.02};
  for (std::size_t i = 0; i < 11; ++i) s.mean.values[i] = values[i];
  for (std::size_t i = 0; i < 11; ++i) s.covariance[i][i] = 0.01;
  s.source_frame = key;
  s.state_time = t;
  s.last_accepted_observation_time = t;
  c.consumed_observation_ids = {7};
  return c;
}

}  // namespace

int main()
{
  const auto t0 = auto_aim::core::TimePoint{} + std::chrono::seconds(200);
  const auto key = auto_aim::core::FrameKey{2, 5};

  // -------------------------------------------------------------------
  // 1. 未初始化目标不得导出快照
  // -------------------------------------------------------------------
  std::printf("1) uninitialized target must not export a snapshot\n");
  {
    auto_aim::Target fresh;
    const auto result = fresh.kinematic_snapshot();
    check(
      result.reason == auto_aim::core::EstimateFailure::uninitialized,
      "a default Target must report uninitialized");
    check(!result.estimate.has_value(), "uninitialized target must not yield an estimate value");
  }

  // -------------------------------------------------------------------
  // 2. isinit 字段不得代替真实状态（不能仅凭历史字段判定）
  // -------------------------------------------------------------------
  std::printf("2) isinit alone must not make a snapshot valid\n");
  {
    auto_aim::Target fresh;
    fresh.isinit = true;  // 伪造历史字段
    const auto result = fresh.kinematic_snapshot();
    check(
      result.reason == auto_aim::core::EstimateFailure::uninitialized,
      "isinit=true without a real state must still be uninitialized");
    check(!result.estimate.has_value(), "forged isinit must not produce an estimate");
  }

  // -------------------------------------------------------------------
  // 3. 提交后可导出，且元数据来自账本
  // -------------------------------------------------------------------
  std::printf("3) snapshot metadata comes from the ledger\n");
  auto_aim::Target target;
  {
    const auto receipt = auto_aim::TargetTransactionProbe::commit_initial(
      target, candidate_for(key, t0, 0));
    check(receipt.state_written, "setup: initialization must succeed");

    const auto result = target.kinematic_snapshot();
    check(result.reason == auto_aim::core::EstimateFailure::none, "committed target must export");
    check(result.estimate.has_value(), "committed target must yield a value");

    if (result.estimate.has_value())
    {
      const auto & s = *result.estimate;
      check(
        s.source_frame.stream_epoch == key.stream_epoch && s.source_frame.frame_id == key.frame_id,
        "snapshot source_frame must be the committed frame");
      check(s.state_time == t0, "snapshot state_time must be the committed image time");
      check(
        s.last_accepted_observation_time == t0,
        "snapshot observation time must be the committed one");
      check(s.state_revision == 1, "first commit must yield state_revision 1");
      check(s.target_generation == 1, "first commit must open generation 1");
      check(s.calibration_key == "cal-v1", "snapshot must carry the committed calibration key");
      check(
        s.model.geometry_catalog_revision == "geo-v1",
        "snapshot must carry the committed geometry revision");
      check(s.model.armor_name == "three", "snapshot must carry the committed model name");
      check(s.initialization == auto_aim::core::Initialization::valid, "snapshot must be valid");
    }
  }

  // -------------------------------------------------------------------
  // 4. 快照是独立值：修改它不影响 Target
  // -------------------------------------------------------------------
  std::printf("4) snapshot is an independent value copy\n");
  {
    const auto first = target.kinematic_snapshot();
    check(first.estimate.has_value(), "setup: snapshot available");

    auto copy = *first.estimate;
    copy.mean.values[0] = -12345.0;
    copy.covariance[0][0] = 999.0;

    // 再次导出必须与第一次完全一致（未被上面那次修改污染）。
    const auto second = target.kinematic_snapshot();
    check(second.estimate.has_value(), "second snapshot available");
    if (second.estimate.has_value())
    {
      check(
        second.estimate->mean.values[0] == first.estimate->mean.values[0],
        "mutating a returned snapshot must not change the Target state");
      check(
        second.estimate->covariance[0][0] == first.estimate->covariance[0][0],
        "mutating a returned snapshot covariance must not change the Target covariance");
    }

    // 同时确认 Target 自身数值未变。
    check(target.ekf_x()[0] != -12345.0, "Target state must be untouched by snapshot mutation");
  }

  // -------------------------------------------------------------------
  // 5. 重置后不得再导出旧快照
  // -------------------------------------------------------------------
  std::printf("5) reset must stop snapshot export\n");
  {
    auto_aim::core::FrameCommitContext ctx;
    ctx.key = auto_aim::core::FrameKey{2, 6};
    ctx.image_time = t0 + std::chrono::milliseconds(16);
    ctx.expected.state_revision = target.commit_cursor().state_revision;
    ctx.expected.target_generation = target.commit_cursor().target_generation;

    const auto receipt = auto_aim::TargetTransactionProbe::reset(target, ctx);
    check(receipt.state_written, "reset must succeed");

    const auto after = target.kinematic_snapshot();
    check(
      after.reason == auto_aim::core::EstimateFailure::uninitialized,
      "after reset the snapshot must be uninitialized, not a stale copy");
    check(!after.estimate.has_value(), "after reset no estimate value may be exported");
  }

  // -------------------------------------------------------------------
  // 6. 几何/标定不符的候选必须被拒绝（不能覆盖旧来源使其看似兼容）
  // -------------------------------------------------------------------
  std::printf("6) mismatched geometry/calibration must be rejected\n");
  {
    auto_aim::Target fresh;
    auto candidate = candidate_for(key, t0, 0);
    candidate.transaction.geometry_catalog_revision = "geo-v2";      // 事务声明 v2
    candidate.estimate.model.geometry_catalog_revision = "geo-v1";   // 候选来自 v1
    const auto receipt =
      auto_aim::TargetTransactionProbe::commit_initial(fresh, candidate);

    check(!receipt.state_written, "geometry mismatch must not write state");
    check(
      receipt.failure == auto_aim::core::CommitFailure::geometry_mismatch,
      "geometry mismatch must be rejected with geometry_mismatch");
    check(!fresh.kinematic_snapshot().estimate.has_value(), "rejected commit must leave no state");
  }

  std::printf("m01_snapshot: %d checks, %d failures\n", g_checks, g_failures);
  return g_failures == 0 ? 0 : 1;
}
