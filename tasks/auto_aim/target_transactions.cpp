// M01：corrected 测量提交（依赖 M05 的候选更新实现）。
//
// 为什么单独成文件（提示词要求 10、完成判定）：
//   commit_associated_frame 必须在内部唯一调用一次
//   observation::apply_accepted_observations 来完成测量候选计算。
//   该函数由 M05 交付，当前仓库里**只有声明、没有定义**。
//   如果把它和纯运动/快照/验证器放在同一个 .cpp 里，那么 M01 的整个目标
//   都会因为缺少这个符号而无法链接，纯运动部分也就无法先交付。
//   因此按提示词要求把它独立放置：M01 先交纯运动/快照/验证器，
//   本文件等 M05 真实交付后，由 M01 与 M00 联调时一并启用。
//
// 契约约束（CONTRACT_DECISIONS v1 / D-2、D-3、D-4）：
//   - 每帧至多一次正式写入；本函数是 measurement 种类。
//   - 先校验事务上下文与候选，再在局部副本上完成全部计算，最后原子替换。
//   - 任一失败路径不得写回 x/P、模型、t_、账本、观测年龄、计数。
//   - 纯预测/关联成功但无接受测量，都不续期 last_accepted。

#include "target.hpp"

#include "tasks/auto_aim/observation/association.hpp"
#include "tasks/auto_aim/core/transaction.hpp"
#include "tools/math_tools.hpp"

namespace auto_aim
{

core::CommitReceipt Target::commit_associated_frame(
  const core::FrameCommitContext & transaction, const core::EstimateSnapshot & predicted_prior,
  const observation::AcceptedObservationBatch & observations)
{
  core::CommitReceipt receipt;
  receipt.key = transaction.key;
  receipt.kind = core::CommitKind::measurement;

  core::FrameCommitContext context = transaction;
  context.kind = core::CommitKind::measurement;

  // --- 1. 上下文校验：重复帧/旧 revision/代次/标定不符一律拒绝 ---
  const core::CommitFailure context_failure =
    core::validate_commit_context(corrected_ledger_, context);
  if (context_failure != core::CommitFailure::none) {
    receipt.failure = context_failure;
    receipt.state_written = false;
    receipt.resulting_cursor = corrected_ledger_.cursor;
    return receipt;
  }

  // --- 2. 无接受测量：本帧没有可提交的测量，不写状态、不续期 ---
  if (observations.matches.empty()) {
    receipt.failure = core::CommitFailure::none;
    receipt.state_written = false;
    receipt.resulting_cursor = corrected_ledger_.cursor;
    return receipt;
  }

  // --- 3. 事务与批次的帧/代次必须一致 ---
  if (observations.key.stream_epoch != transaction.key.stream_epoch ||
      observations.key.frame_id != transaction.key.frame_id) {
    receipt.failure = core::CommitFailure::frame_mismatch;
    receipt.state_written = false;
    receipt.resulting_cursor = corrected_ledger_.cursor;
    return receipt;
  }
  if (observations.target_generation != corrected_ledger_.cursor.target_generation) {
    receipt.failure = core::CommitFailure::generation_mismatch;
    receipt.state_written = false;
    receipt.resulting_cursor = corrected_ledger_.cursor;
    return receipt;
  }
  if (observations.image_time != transaction.image_time) {
    receipt.failure = core::CommitFailure::time_mismatch;
    receipt.state_written = false;
    receipt.resulting_cursor = corrected_ledger_.cursor;
    return receipt;
  }
  if (!transaction.geometry_catalog_revision.empty() &&
      !observations.geometry_catalog_revision.empty() &&
      observations.geometry_catalog_revision != transaction.geometry_catalog_revision) {
    receipt.failure = core::CommitFailure::geometry_mismatch;
    receipt.state_written = false;
    receipt.resulting_cursor = corrected_ledger_.cursor;
    return receipt;
  }

  for (const auto & match : observations.matches) {
    if (match.model_index >= predicted_prior.model.armor_count) {
      receipt.failure = core::CommitFailure::invalid_candidate;
      receipt.resulting_cursor = corrected_ledger_.cursor;
      return receipt;
    }
  }
  // --- 4. 候选计算：唯一一次调用 M05 的实现，内部不再做运动预测 ---
  //
  // 注意：apply_accepted_observations 由 M05 交付。在它落地之前，
  // 本文件不会提供任何替代实现（契约明确禁止为链接通过提供恒成功/空测量桩）。
  // 因此本翻译单元在 M05 交付前不参与任何目标的编译；见交付说明中的启用条件。
  const observation::CandidateUpdateResult candidate =
    observation::apply_accepted_observations(predicted_prior, observations);

  if (
    candidate.reason != observation::Rejection::none || !candidate.posterior.has_value()) {
    // 数值失败丢弃整批候选，绝不部分写回（D-4）。
    receipt.failure = core::CommitFailure::numerical_failure;
    receipt.state_written = false;
    receipt.resulting_cursor = corrected_ledger_.cursor;
    return receipt;
  }

  // --- 5. 提交前再次校验收到的候选（防止候选本身违反契约） ---
  const core::CommitFailure candidate_failure =
    core::validate_commit_candidate(corrected_ledger_, context, *candidate.posterior);
  if (candidate_failure != core::CommitFailure::none) {
    receipt.failure = candidate_failure;
    receipt.state_written = false;
    receipt.resulting_cursor = corrected_ledger_.cursor;
    return receipt;
  }

  // --- 6. 原子替换：先算好完整下一状态，再一次性写入 ---
  const core::EstimateSnapshot & posterior = *candidate.posterior;

  core::CommitCursor next_cursor;
  next_cursor.target_generation = corrected_ledger_.cursor.target_generation;  // 测量不改代次
  next_cursor.state_revision = corrected_ledger_.cursor.state_revision + 1;
  next_cursor.last_committed_frame = transaction.key;

  // 与 commit_initial_estimate 一致：先建立 11 维存储再写入，
  // 避免对默认构造得到的空 x/P 做越界下标访问。
  Eigen::VectorXd next_x(static_cast<int>(core::state_dimension));
  Eigen::MatrixXd next_P(
    static_cast<int>(core::state_dimension), static_cast<int>(core::state_dimension));
  for (std::size_t i = 0; i < core::state_dimension; ++i)
    next_x[static_cast<int>(i)] = posterior.mean.values[i];
  for (std::size_t i = 0; i < core::state_dimension; ++i)
    for (std::size_t j = 0; j < core::state_dimension; ++j)
      next_P(static_cast<int>(i), static_cast<int>(j)) = posterior.covariance[i][j];

  ekf_.x = next_x;
  ekf_.P = next_P;

  corrected_model_ = posterior.model;
  t_ = transaction.image_time;
  initialization_ = posterior.initialization;
  isinit = true;

  corrected_ledger_.cursor = next_cursor;
  corrected_ledger_.last_accepted_observation_time = transaction.image_time;
  if (!transaction.calibration_key.empty())
    corrected_ledger_.calibration_key = transaction.calibration_key;

  // 观测计数只统计真正被提交使用的观测（候选阶段的计数不算数）。
  // 切板字段与后验在同一成功路径写回；Aimer 使用 jumped 选择旋转选板。
  const int selected_id = static_cast<int>(observations.matches.front().model_index);
  is_switch_ = selected_id != last_id;
  if (is_switch_) { ++switch_count_; jumped = true; }
  last_id = selected_id;
  ++update_count_;
  is_converged_ = convergence_ready();
  corrected_model_->rules.converged = is_converged_;

  receipt.state_written = true;
  receipt.failure = core::CommitFailure::none;
  receipt.resulting_cursor = next_cursor;
  receipt.consumed_observation_ids = candidate.applied_observation_ids;
  receipt.last_accepted_observation_time = transaction.image_time;
  return receipt;
}

core::CommitReceipt Target::commit_prediction(
  const core::FrameCommitContext & transaction, const core::EstimateSnapshot & prediction)
{
  auto context = transaction;
  context.kind = core::CommitKind::prediction_only;
  core::CommitReceipt receipt;
  receipt.key = context.key;
  receipt.kind = context.kind;
  receipt.resulting_cursor = corrected_ledger_.cursor;
  receipt.last_accepted_observation_time = corrected_ledger_.last_accepted_observation_time;
  receipt.failure = core::validate_commit_candidate(corrected_ledger_, context, prediction);
  if (receipt.failure != core::CommitFailure::none) return receipt;
  if (core::validate_estimate(prediction) != core::EstimateFailure::none) {
    receipt.failure = core::CommitFailure::numerical_failure;
    return receipt;
  }
  Eigen::VectorXd next_x(core::state_dimension);
  Eigen::MatrixXd next_P(core::state_dimension, core::state_dimension);
  for (std::size_t i = 0; i < core::state_dimension; ++i) {
    next_x[i] = prediction.mean.values[i];
    for (std::size_t j = 0; j < core::state_dimension; ++j)
      next_P(i, j) = prediction.covariance[i][j];
  }
  ekf_.x = std::move(next_x);
  ekf_.P = std::move(next_P);
  t_ = context.image_time;
  ++corrected_ledger_.cursor.state_revision;
  corrected_ledger_.cursor.last_committed_frame = context.key;
  receipt.resulting_cursor = corrected_ledger_.cursor;
  receipt.state_written = true;
  return receipt;
}

}  // namespace auto_aim
