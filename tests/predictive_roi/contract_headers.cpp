// 只编译不链接：验证 const/值快照/坐标域/观测输入边界，不能证明算法行为。
#include <type_traits>
#include "tasks/auto_aim/roi/debug.hpp"
#include "tasks/auto_aim/runtime/frame_processor.hpp"
#include "tasks/auto_aim/evaluation/replay.hpp"
#include "behavior_cases.hpp"
namespace roi = auto_aim::roi;
namespace core = auto_aim::core;
namespace obs = auto_aim::observation;
using PredictSignature = roi::PredictionResult (*)(
  const roi::TrackingSnapshot &, const roi::FrameContext &,
  const core::FrameEligibility &, const core::GeometryContext &, const roi::RoiConfig &);
static_assert(std::is_same_v<decltype(&roi::predict_to_frame), PredictSignature>);
using PropagateSignature = core::EstimateResult (*)(const core::EstimateSnapshot &, core::TimePoint);
static_assert(std::is_same_v<decltype(&core::propagate_estimate), PropagateSignature>);
using PrepareSignature = roi::PreparedFrame (*)(
  const roi::FrameContext &, const core::FrameEligibility &, const auto_aim::Tracker &,
  const auto_aim::Solver &, const roi::SchedulerState &, const roi::PipelineConfig &,
  const roi::PlanningEvidence &);
static_assert(std::is_same_v<decltype(&roi::prepare_frame), PrepareSignature>);
using RestoreSignature = roi::RestoreResult (*)(const obs::NetworkDetections &, const roi::FrameTransform &);
static_assert(std::is_same_v<decltype(&roi::restore_to_original), RestoreSignature>);
static_assert(!std::is_invocable_v<RestoreSignature, const obs::ImageDetections &, const roi::FrameTransform &>);
static_assert(std::is_same_v<decltype(core::EstimateSnapshot::mean), core::KinematicState>);
static_assert(std::is_same_v<decltype(core::EstimateSnapshot::covariance), core::StateCovariance>);
static_assert(std::is_copy_constructible_v<core::EstimateSnapshot>);
// 噪声选择必须在关联内部发生：接口接受 NoiseConfig 与质量记录，
// 门控和后验共用选定的 R；默认参数保持旧调用可用。
using AssociateSignature = obs::AcceptedObservationBatch (*)(
  const core::EstimateSnapshot &, const obs::ObservationBatch &,
  const obs::PoseSolveResult &, const obs::AssociationConfig &, const obs::NoiseConfig &,
  const std::vector<obs::QualityRecord> &);
static_assert(std::is_same_v<decltype(&obs::associate_frame), AssociateSignature>);
static_assert(!std::is_convertible_v<roi::ProjectionResult, obs::ObservationBatch>);
static_assert(!std::is_convertible_v<roi::ProjectedArmor, obs::ImageDetection>);
using GeometrySignature = core::GeometryReadiness (*)(
  const core::ArmorGeometry &, const core::GeometryContext &);
static_assert(std::is_same_v<decltype(&core::evaluate_geometry_readiness), GeometrySignature>);
using ResolveGeometrySignature = obs::GeometryResolution (*)(
  const obs::ImageDetection &, const core::ObservationDefinition &, const core::GeometryContext &);
static_assert(std::is_same_v<decltype(&obs::resolve_geometry), ResolveGeometrySignature>);
static_assert(std::is_same_v<decltype(core::ArmorGeometry::pnp_object_points), std::vector<core::ObjectFeaturePoint>>);
static_assert(std::is_same_v<decltype(obs::ObservationBatch::definition), core::ObservationDefinition>);
using YawRateSignature = double (core::KinematicState::*)() const;
static_assert(std::is_same_v<decltype(&core::KinematicState::yaw_rate_rad_s), YawRateSignature>);
using CandidateUpdateSignature = obs::CandidateUpdateResult (*)(
  const core::EstimateSnapshot &, const obs::AcceptedObservationBatch &);
static_assert(std::is_same_v<decltype(&obs::apply_accepted_observations), CandidateUpdateSignature>);
static_assert(!std::is_convertible_v<obs::CandidateUpdateResult, core::CommitReceipt>);
static_assert(!std::is_convertible_v<roi::PredictionResult, obs::InitializationCandidate>);
using ProcessSignature = auto_aim::runtime::ProcessedFrame (auto_aim::runtime::FrameProcessor::*)(
  const auto_aim::runtime::FrameRequest &);
static_assert(std::is_same_v<decltype(&auto_aim::runtime::FrameProcessor::process), ProcessSignature>);
static_assert(std::is_same_v<decltype(roi::InferenceJob::geometry), core::GeometryContext>);
