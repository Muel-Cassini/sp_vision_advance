#ifndef AUTO_AIM__OBSERVATION__ASSOCIATION_HPP
#define AUTO_AIM__OBSERVATION__ASSOCIATION_HPP
#include "quality.hpp"
#include "types.hpp"
#include <list>
#include "tasks/auto_aim/core/estimate.hpp"
namespace auto_aim { struct Armor; }

namespace auto_aim::observation
{
struct AssociationConfig
{
  std::optional<double> nis_upper_probability, max_reprojection_error_px, min_camera_depth_m;
  std::optional<core::Seconds> max_observation_age;
  bool retain_class_evidence = true;
  // 类别冲突不能无条件软化；新装甲尺寸/身份未确认，拒绝对应几何假设。
  std::string class_compatibility_policy_key;
};
using MeasurementJacobian = std::array<std::array<double, core::state_dimension>, 4>;
struct InnovationStatistics
{
  Measurement4 prior_residual{};
  Covariance4 prior_S{};
  std::size_t dimension = 4;
  double nis = 0, upper_threshold = 0;
  bool accepted = false;
};
struct AcceptedMatch
{
  ObservationId observation_id = 0;
  std::size_t model_index = 0;
  PoseHypothesis pose;
  InnovationStatistics innovation;
  // 本帧**合法选定**的噪声：门控用它算 S，后验更新必须用同一份，
  // 不能再回头读 pose.calibrated_measurement_R 绕过校准门控。
  Covariance4 measurement_R{};
  NoiseDecision measurement_noise;
};
struct AcceptedObservationBatch
{
  core::FrameKey key;
  core::TimePoint image_time{}, prior_state_time{};
  std::uint64_t target_generation = 0;
  std::string geometry_catalog_revision;
  std::vector<AcceptedMatch> matches;
  std::vector<RejectedObservation> rejected;
};
struct CandidateUpdateResult
{
  std::optional<core::EstimateSnapshot> posterior;
  // 仅候选后验已使用的观测；不是正式提交计数，失败时不能续期。
  std::vector<ObservationId> applied_observation_ids;
  Rejection reason = Rejection::none;
};

struct ObservationBuildResult
{
  std::optional<ObservationBatch> batch;
  std::vector<RejectedObservation> rejected;
};
// Decider 过滤后按 observation_id 连接类别证据与最终原图角点；不按列表位置猜。
// 校验 ID 唯一、帧键、点序/凸性/非退化/有限值，不能把不匹配记录拼成真观测。
// 保留 weights/keypoint 定义；未知物点可保留为待解几何证据，不提前认定可更新。
ObservationBuildResult build_observation_batch(
  const std::list<auto_aim::Armor> & filtered_armors, const ImageDetections & evidence,
  const core::FrameContext & frame);
// PnP 前解析物理几何：权重/类别映射/关键点语义/物点 ID 必须对应已确认资产。
// 新屏未知时明确拒绝；allow_legacy_reference 不能把旧灯条几何套给新屏。
GeometryResolution resolve_geometry(
  const ImageDetection & observation, const core::ObservationDefinition & definition,
  const core::GeometryContext & geometry);
// G0/G2：更新前计算 r=z-h(x_prior)、S=H P_prior H^T+R，分解求解而非显式逆。
// 检查有限值/正定性；按实际维度和上分位概率取阈值。无真值不输出 NEES。
std::optional<InnovationStatistics> evaluate_prior_innovation(
  const Measurement4 & residual, const MeasurementJacobian & H,
  const core::StateCovariance & prior_P, const Covariance4 & R,
  const AssociationConfig & config);
// 一帧联合、一对一；多个 PnP 解作为同观测的备选，不是多条独立观测。
// 所有候选基于同一 prior，关联不修改 Target，不能因同号码/同尺寸就 found。
// 姿态候选的 geometry_key 必须兼容 prior；接受批次携带目录版本供提交再次检查。
// G4显式校准后才使用calibrated_measurement_R；否则门控/更新共用原legacy_geometry_R。
AcceptedObservationBatch associate_frame(
  const core::EstimateSnapshot & prior, const ObservationBatch & observations,
  const PoseSolveResult & poses, const AssociationConfig & config,
  const NoiseConfig & noise = NoiseConfig{},
  const std::vector<QualityRecord> & qualities = {});
// 首次发现：真实检测、合法 PnP、几何/类别兼容；无先验时不强行做创新检验。
std::optional<PoseHypothesis> select_initial_observation(
  const ObservationBatch & observations, const PoseSolveResult & poses,
  const AssociationConfig & config);
// 主链路只接收合法 PnP 位姿；像素域 EKF 不在本阶段接口内。
// 纯候选计算，不改 Target/账本/观测年龄，无第二次运动预测。
// 仅 Target::commit_associated_frame 在一次提交中调用一次；外层不得先调用再重算提交。
// 多个匹配各用一次；数值失败丢弃整批候选，不能部分写回正式状态。
CandidateUpdateResult apply_accepted_observations(
  const core::EstimateSnapshot & predicted_prior, const AcceptedObservationBatch & accepted);
}  // namespace auto_aim::observation
#endif
