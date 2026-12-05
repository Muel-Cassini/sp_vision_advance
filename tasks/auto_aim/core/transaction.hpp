#ifndef AUTO_AIM__CORE__TRANSACTION_HPP
#define AUTO_AIM__CORE__TRANSACTION_HPP
#include "estimate.hpp"

namespace auto_aim::core
{
struct CommitCursor
{
  std::uint64_t target_generation = 0, state_revision = 0;
  std::optional<FrameKey> last_committed_frame;
};
enum class CommitKind { none, initialization, prediction_only, measurement, reset };
struct FrameCommitContext
{
  FrameKey key;
  TimePoint image_time{};
  CommitCursor expected;
  CommitKind kind = CommitKind::none;
  std::string calibration_key, geometry_catalog_revision;
};
enum class CommitFailure
{
  none, duplicate_frame, stale_revision, generation_mismatch, frame_mismatch,
  time_mismatch, geometry_mismatch, calibration_mismatch, invalid_candidate,
  repeated_observation, numerical_failure
};
struct CommitReceipt
{
  FrameKey key;
  CommitKind kind = CommitKind::none;
  CommitFailure failure = CommitFailure::none;
  CommitCursor resulting_cursor;
  bool state_written = false;
  std::vector<std::uint64_t> consumed_observation_ids;
  std::optional<TimePoint> last_accepted_observation_time;
};
struct CommitLedger
{
  // 仅 Target 的正式提交方法维护；不保存第二套 x/P。
  CommitCursor cursor;
  std::optional<TimePoint> last_accepted_observation_time;
  std::string calibration_key;
};
// 提交前校验：相同帧再次提交/旧 revision/代次或资产不符全部拒绝，不静默重复融合。
// 函数只检查；真正写 x/P、模型、时刻、账本和观测时间必须作为同一事务完成。
CommitFailure validate_commit_context(
  const CommitLedger & ledger, const FrameCommitContext & context);
CommitFailure validate_commit_candidate(
  const CommitLedger & ledger, const FrameCommitContext & context,
  const EstimateSnapshot & candidate);
}  // namespace auto_aim::core
#endif
