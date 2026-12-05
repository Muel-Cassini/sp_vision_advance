// M01 主责验收：
//   g2_duplicate_commit_rejected
//   g2_stale_transaction_rejected
//   g2_atomic_commit_single_prediction（无 M05 的部分：初始化/重置互斥与原子性）
//
// 私有提交方法经 M01 提交给 M00 审查的最小测试接缝 TargetTransactionProbe 访问；
// 未使用任何 -Dprivate=public 之类的宏污染生产代码。
//
// 本测试只覆盖**不依赖 M05** 的两类事务：初始化提交与重置提交。
// 测量提交 commit_associated_frame 需要 observation::apply_accepted_observations，
// 该符号由 M05 交付前不存在，故此处不测、也不桩接。

#include <chrono>
#include <cstdio>
#include <string>

#include "tasks/auto_aim/core/estimate.hpp"
#include "tasks/auto_aim/core/transaction.hpp"
#include "tasks/auto_aim/target.hpp"

namespace auto_aim
{
// 测试接缝的具体定义：仅转发到私有成员，不做任何额外逻辑。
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

auto_aim::core::EstimateSnapshot valid_estimate(
  auto_aim::core::FrameKey key, auto_aim::core::TimePoint image_time)
{
  auto_aim::core::EstimateSnapshot s;
  s.initialization = auto_aim::core::Initialization::valid;
  s.model.rules.kind = auto_aim::core::ModelKind::normal;
  s.model.armor_count = 4;
  s.model.armor_name = "three";

  const double values[11] = {1.0, 0.1, 2.0, 0.2, 0.9, 0.0, 0.3, 1.0, 0.2, 0.01, -0.01};
  for (std::size_t i = 0; i < 11; ++i) s.mean.values[i] = values[i];
  for (std::size_t i = 0; i < 11; ++i)
  {
    s.covariance[i][i] = 0.01;
    for (std::size_t j = i + 1; j < 11; ++j)
    {
      s.covariance[i][j] = 0.0;
      s.covariance[j][i] = 0.0;
    }
  }
  s.source_frame = key;
  s.state_time = image_time;
  s.last_accepted_observation_time = image_time;
  return s;
}

auto_aim::observation::InitializationCandidate make_candidate(
  auto_aim::core::FrameKey key, auto_aim::core::TimePoint image_time,
  std::uint64_t expected_generation)
{
  auto_aim::observation::InitializationCandidate c;
  c.transaction.kind = auto_aim::core::CommitKind::initialization;
  c.transaction.key = key;
  c.transaction.image_time = image_time;
  c.transaction.expected.state_revision = 0;
  c.transaction.expected.target_generation = expected_generation;
  c.estimate = valid_estimate(key, image_time);
  c.consumed_observation_ids = {1001};
  return c;
}

// 用于证明"失败后状态完全不变"的快照。
struct StateFingerprint
{
  Eigen::VectorXd x;
  Eigen::MatrixXd P;
  auto_aim::core::CommitCursor cursor;
  bool same_as(const StateFingerprint & other) const
  {
    if (x.size() != other.x.size()) return false;
    if (x.size() > 0 && (x - other.x).cwiseAbs().maxCoeff() != 0.0) return false;
    if (P.size() > 0 && (P - other.P).cwiseAbs().maxCoeff() != 0.0) return false;
    return cursor.state_revision == other.cursor.state_revision &&
           cursor.target_generation == other.cursor.target_generation;
  }
};

StateFingerprint fingerprint(const auto_aim::Target & t)
{
  StateFingerprint f;
  f.x = t.ekf_x();
  f.P = t.ekf().P;
  f.cursor = t.commit_cursor();
  return f;
}

}  // namespace

int main()
{
  using auto_aim::core::CommitFailure;
  using auto_aim::core::CommitKind;

  const auto t0 = auto_aim::core::TimePoint{} + std::chrono::seconds(100);
  const auto t1 = t0 + std::chrono::milliseconds(16);
  const auto key1 = auto_aim::core::FrameKey{1, 10};
  const auto key2 = auto_aim::core::FrameKey{1, 11};

  // -------------------------------------------------------------------
  // 1. 初始化提交成功：状态、账本、代次一次性写入
  // -------------------------------------------------------------------
  std::printf("1) successful initialization commit\n");
  {
    auto_aim::Target target;
    const auto before = fingerprint(target);

    const auto candidate = make_candidate(key1, t0, 0);
    const auto receipt = auto_aim::TargetTransactionProbe::commit_initial(target, candidate);

    check(receipt.state_written, "initialization must write state");
    check(receipt.failure == CommitFailure::none, "initialization must not report a failure");
    check(receipt.kind == CommitKind::initialization, "receipt kind must be initialization");

    const auto after = fingerprint(target);
    check(after.x.size() == 11, "committed target must hold an 11-dim state");
    check(
      after.cursor.state_revision == before.cursor.state_revision + 1,
      "initialization must bump state_revision by exactly 1");
    check(
      after.cursor.target_generation == before.cursor.target_generation + 1,
      "initialization must open a new generation");
    check(!before.same_as(after), "state must actually change on success");
    check(target.armor_count() == 4, "armor_count must come from the committed model");
  }

  // -------------------------------------------------------------------
  // 2. 同帧重复提交必须拒绝，且状态零写回
  // -------------------------------------------------------------------
  std::printf("2) duplicate frame commit must be rejected\n");
  {
    auto_aim::Target target;
    const auto first = auto_aim::TargetTransactionProbe::commit_initial(
      target, make_candidate(key1, t0, 0));
    check(first.state_written, "first commit must succeed");

    const auto frozen = fingerprint(target);

    // 同一帧再提交一次（用新的候选内容，确保不是"内容相同所以被忽略"）。
    auto second_candidate = make_candidate(key1, t0, target.commit_cursor().target_generation);
    second_candidate.estimate.mean.values[0] = 999.0;  // 若被写入会立刻暴露
    const auto second =
      auto_aim::TargetTransactionProbe::commit_initial(target, second_candidate);

    check(!second.state_written, "duplicate frame must not write state");
    check(
      second.failure == CommitFailure::duplicate_frame,
      "duplicate frame must be rejected with duplicate_frame");
    check(
      frozen.same_as(fingerprint(target)),
      "duplicate rejection must leave x/P/cursor bit-identical");
    check(
      target.ekf_x()[0] != 999.0,
      "duplicate rejection must not leak the rejected candidate into the state");
  }

  // -------------------------------------------------------------------
  // 3. 过期 revision 拒绝
  // -------------------------------------------------------------------
  std::printf("3) stale revision must be rejected\n");
  {
    auto_aim::Target target;
    auto_aim::TargetTransactionProbe::commit_initial(target, make_candidate(key1, t0, 0));
    const auto frozen = fingerprint(target);

    auto stale = make_candidate(key2, t1, target.commit_cursor().target_generation);
    stale.transaction.expected.state_revision = 0;  // 已是 1，故过期
    const auto receipt = auto_aim::TargetTransactionProbe::commit_initial(target, stale);

    check(!receipt.state_written, "stale revision must not write state");
    check(
      receipt.failure == CommitFailure::stale_revision,
      "stale revision must be rejected with stale_revision");
    check(frozen.same_as(fingerprint(target)), "stale rejection must leave state bit-identical");
  }

  // -------------------------------------------------------------------
  // 4. 错误代次拒绝
  // -------------------------------------------------------------------
  std::printf("4) generation mismatch must be rejected\n");
  {
    auto_aim::Target target;
    auto_aim::TargetTransactionProbe::commit_initial(target, make_candidate(key1, t0, 0));
    const auto frozen = fingerprint(target);

    auto wrong_gen = make_candidate(key2, t1, 42);  // 实际是 1
    wrong_gen.transaction.expected.state_revision = target.commit_cursor().state_revision;
    const auto receipt = auto_aim::TargetTransactionProbe::commit_initial(target, wrong_gen);

    check(!receipt.state_written, "generation mismatch must not write state");
    check(
      receipt.failure == CommitFailure::generation_mismatch,
      "generation mismatch must be rejected with generation_mismatch");
    check(
      frozen.same_as(fingerprint(target)), "generation rejection must leave state bit-identical");
  }

  // -------------------------------------------------------------------
  // 5. 初始化未消费观测必须拒绝（消费恰好一次）
  // -------------------------------------------------------------------
  std::printf("5) initialization without consumed observation must be rejected\n");
  {
    auto_aim::Target target;
    auto candidate = make_candidate(key1, t0, 0);
    candidate.consumed_observation_ids.clear();
    const auto receipt = auto_aim::TargetTransactionProbe::commit_initial(target, candidate);

    check(!receipt.state_written, "initialization without consumed observation must not write");
    check(
      receipt.failure == CommitFailure::invalid_candidate,
      "empty consumed set must be rejected as invalid_candidate");
    check(
      target.ekf_x().size() != 11,
      "rejected initialization must not create an 11-dim state");
  }

  // -------------------------------------------------------------------
  // 6. 非法候选数值（NaN）拒绝，且不部分写回
  // -------------------------------------------------------------------
  std::printf("6) non-finite candidate must be rejected atomically\n");
  {
    auto_aim::Target target;
    auto candidate = make_candidate(key1, t0, 0);
    candidate.estimate.mean.values[3] = std::nan("");
    const auto receipt = auto_aim::TargetTransactionProbe::commit_initial(target, candidate);

    check(!receipt.state_written, "NaN candidate must not write state");
    check(
      receipt.failure == CommitFailure::numerical_failure,
      "NaN candidate must be rejected with numerical_failure");
    check(target.ekf_x().size() != 11, "NaN rejection must not create any state");
  }

  // -------------------------------------------------------------------
  // 7. 重置提交：清空状态并推进代次，使旧 prior 失效
  // -------------------------------------------------------------------
  std::printf("7) reset must invalidate the previous generation\n");
  {
    auto_aim::Target target;
    auto_aim::TargetTransactionProbe::commit_initial(target, make_candidate(key1, t0, 0));
    const auto gen_before = target.commit_cursor().target_generation;

    auto_aim::core::FrameCommitContext reset_ctx;
    reset_ctx.key = key2;
    reset_ctx.image_time = t1;
    reset_ctx.expected.state_revision = target.commit_cursor().state_revision;
    reset_ctx.expected.target_generation = gen_before;

    const auto receipt = auto_aim::TargetTransactionProbe::reset(target, reset_ctx);
    check(receipt.state_written, "reset must write state");
    check(target.ekf_x().size() != 11, "reset must clear the 11-dim state");
    check(
      target.commit_cursor().target_generation == gen_before + 1,
      "reset must open a new generation");
    check(
      target.kinematic_snapshot().reason == auto_aim::core::EstimateFailure::uninitialized,
      "after reset, the snapshot must report uninitialized rather than serving a stale state");
  }

  // -------------------------------------------------------------------
  // 8. 每帧至多一次正式事务：初始化后再重置到同一帧必须被拒
  // -------------------------------------------------------------------
  std::printf("8) at most one formal transaction per frame\n");
  {
    auto_aim::Target target;
    auto_aim::TargetTransactionProbe::commit_initial(target, make_candidate(key1, t0, 0));
    const auto frozen = fingerprint(target);

    auto_aim::core::FrameCommitContext same_frame_ctx;
    same_frame_ctx.key = key1;  // 同一帧
    same_frame_ctx.image_time = t0;
    same_frame_ctx.expected.state_revision = target.commit_cursor().state_revision;
    same_frame_ctx.expected.target_generation = target.commit_cursor().target_generation;

    const auto receipt = auto_aim::TargetTransactionProbe::reset(target, same_frame_ctx);
    check(!receipt.state_written, "a second transaction in the same frame must be rejected");
    check(
      receipt.failure == CommitFailure::duplicate_frame,
      "same-frame second transaction must report duplicate_frame");
    check(
      frozen.same_as(fingerprint(target)),
      "same-frame rejection must leave state bit-identical");
  }

  std::printf("m01_transaction: %d checks, %d failures\n", g_checks, g_failures);
  return g_failures == 0 ? 0 : 1;
}
