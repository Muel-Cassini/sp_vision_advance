#ifndef AUTO_AIM__OBSERVATION__INITIALIZATION_HPP
#define AUTO_AIM__OBSERVATION__INITIALIZATION_HPP
#include "association.hpp"
#include "tasks/auto_aim/core/transaction.hpp"

namespace auto_aim::observation
{
struct InitialModelRule
{
  core::ModelDescriptor model;
  std::optional<double> initial_radius_m;
  std::optional<core::StateCovariance> initial_covariance;
  std::string evidence_key;
};
struct InitializationConfig { std::vector<InitialModelRule> model_rules; };
struct InitializationCandidate
{
  core::FrameCommitContext transaction;
  core::EstimateSnapshot estimate;
  std::vector<ObservationId> consumed_observation_ids;
};
struct InitializationResult
{
  std::optional<InitializationCandidate> candidate;
  Rejection reason = Rejection::invalid_geometry;
};
// Tracker 负责调用：合法真实 PnP + 解析后的几何 + 有依据的模型规则 -> 11维初值。
// 不猜装甲数/半径/P0；没有 prior 时不做 NIS，不把 ROI 查询结果当初始化来源。
// 只构造候选，不写 Target。初始化消费该观测一次，同帧不能再做测量更新。
InitializationResult make_initial_estimate(
  const PoseHypothesis & observation, const GeometryResolution & geometry,
  const InitialModelRule & model, const core::FrameContext & frame,
  const core::FrameCommitContext & transaction, std::uint64_t next_generation);
std::vector<std::string> validate_initialization_config(const InitializationConfig & config);
}  // namespace auto_aim::observation
#endif
