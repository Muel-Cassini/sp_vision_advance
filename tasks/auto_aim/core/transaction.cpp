// M01 实现：提交前置校验（只检查，不写状态）。
//
// 契约来源：CONTRACT_DECISIONS v1
//   D-2  每帧五选一：none / initialization / prediction_only / measurement / reset。
//   D-4  失败不续期：state_written=false 时 x/P/模型/t/账本/观测年龄/计数全部保持原值。
//
// 本文件严格只做**校验**。真正的写入由 Target 的私有提交方法完成，
// 且必须是"先构造完整下一状态，再原子替换"。

#include "transaction.hpp"

#include <cmath>

namespace auto_aim::core
{
namespace
{

bool same_frame(const FrameKey & a, const FrameKey & b)
{
  return a.stream_epoch == b.stream_epoch && a.frame_id == b.frame_id;
}

// 只有 initialization / measurement 才允许续期观测时间（D-4）。
bool kind_may_refresh_observation_time(CommitKind kind)
{
  return kind == CommitKind::initialization || kind == CommitKind::measurement;
}

// 只有 initialization / reset 才允许改变代次（D-3 层 B）。
bool kind_may_change_generation(CommitKind kind)
{
  return kind == CommitKind::initialization || kind == CommitKind::reset;
}

}  // namespace

CommitFailure validate_commit_context(
  const CommitLedger & ledger, const FrameCommitContext & context)
{
  // 1. 提交种类必须是五选一中的具名项；none 表示"本帧无正式写入"，不得执行。
  if (context.kind == CommitKind::none) return CommitFailure::invalid_candidate;

  // 2. 相同帧二次提交必须拒绝（契约 10：相同帧提交拒绝）。
  if (ledger.cursor.last_committed_frame.has_value() &&
      same_frame(*ledger.cursor.last_committed_frame, context.key))
  {
    return CommitFailure::duplicate_frame;
  }

  // 3. 旧 revision 拒绝：调用方声明的期望 revision 必须等于账本当前值。
  if (context.expected.state_revision != ledger.cursor.state_revision)
    return CommitFailure::stale_revision;

  // 4. 代次不符拒绝。
  if (context.expected.target_generation != ledger.cursor.target_generation)
    return CommitFailure::generation_mismatch;

  // 5. 代次只能在 initialization / reset 时改变（其它种类声明新代次即非法）。
  if (!kind_may_change_generation(context.kind) &&
      context.expected.target_generation != ledger.cursor.target_generation)
  {
    return CommitFailure::generation_mismatch;
  }

  // 6. 标定不符拒绝：空字符串表示"未声明"，不做比较（由调用方决定是否必须给）。
  if (!context.calibration_key.empty() && !ledger.calibration_key.empty() &&
      context.calibration_key != ledger.calibration_key)
  {
    return CommitFailure::calibration_mismatch;
  }

  // 7. 时间必须有效：默认构造的 TimePoint 视为未提供，直接拒绝。
  if (context.image_time == TimePoint{}) return CommitFailure::time_mismatch;

  return CommitFailure::none;
}

CommitFailure validate_commit_candidate(
  const CommitLedger & ledger, const FrameCommitContext & context,
  const EstimateSnapshot & candidate)
{
  // 先过上下文校验；任何上下文失败都不应继续看候选。
  const CommitFailure context_failure = validate_commit_context(ledger, context);
  if (context_failure != CommitFailure::none) return context_failure;

  // 1. 候选必须携带本帧的帧键，防止把别的帧的结果提交进来。
  if (!same_frame(candidate.source_frame, context.key))
  {
    // 初始化候选在构造时 source_frame 可能就是本帧；若为空则视为帧不符。
    if (!same_frame(candidate.source_frame, FrameKey{})) return CommitFailure::frame_mismatch;
  }

  // 2. 候选状态时间必须等于事务声明的图像时刻。
  if (candidate.state_time != context.image_time) return CommitFailure::time_mismatch;

  // 3. 几何目录版本必须与事务一致（只在两者都非空时比较）。
  if (!context.geometry_catalog_revision.empty() &&
      !candidate.model.geometry_catalog_revision.empty() &&
      candidate.model.geometry_catalog_revision != context.geometry_catalog_revision)
  {
    return CommitFailure::geometry_mismatch;
  }

  // 4. 候选数值必须合法：未初始化/非法模型/非有限值/非法协方差一律拒绝。
  if (candidate.initialization != Initialization::valid) return CommitFailure::invalid_candidate;
  if (candidate.model.rules.kind == ModelKind::unknown) return CommitFailure::invalid_candidate;

  for (double value : candidate.mean.values)
  {
    if (!std::isfinite(value)) return CommitFailure::numerical_failure;
  }
  for (const auto & row : candidate.covariance)
  {
    for (double value : row)
    {
      if (!std::isfinite(value)) return CommitFailure::numerical_failure;
    }
  }

  if (validate_estimate(candidate) != EstimateFailure::none)
    return CommitFailure::numerical_failure;

  // 5. 只有 initialization / measurement 允许携带"已消费观测"。
  //    纯预测与重置若声称消费了观测，说明调用方混淆了候选与提交语义。
  if (!kind_may_refresh_observation_time(context.kind) &&
      candidate.last_accepted_observation_time != ledger.last_accepted_observation_time)
  {
    return CommitFailure::invalid_candidate;
  }

  return CommitFailure::none;
}

}  // namespace auto_aim::core
