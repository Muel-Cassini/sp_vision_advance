#ifndef AUTO_AIM__ROI__PIPELINE_HPP
#define AUTO_AIM__ROI__PIPELINE_HPP
#include "transform.hpp"
#include "frame_context.hpp"
#include "network.hpp"
#include "tasks/auto_aim/observation/association.hpp"
#include "uncertainty.hpp"
#include "resolution.hpp"
#include "tasks/auto_aim/observation/quality.hpp"
#include "tasks/auto_aim/observation/localizer.hpp"
namespace auto_aim { class YOLO; }
namespace auto_aim::roi
{
struct DetectionFrame;
struct PipelineConfig
{
  // 同一帧使用同一不可变配置；资产切换只在帧边界发生，旧结果按来源版本拒绝。
  std::string revision;
  ExecutionProfile profile = ExecutionProfile::upstream_reference;
  core::FramePolicy frame_policy;
  observation::AssociationConfig association;
  core::GeometryContext geometry;
  observation::CornerRefinementPolicy corner_refinement = observation::CornerRefinementPolicy::detector_only;
  RoiConfig roi;
  // 全为G4声明配置，默认关闭；不意味着算法/兼容资产已实现。
  UncertaintyConfig uncertainty;
  ResolutionConfig resolution;
  observation::NoiseConfig noise;
  observation::LocalizationConfig localizer;
};
struct PreparedFrame
{
  FrameContext frame;
  core::FrameEligibility eligibility;
  SnapshotResult snapshot;
  PredictionResult prediction;
  ProjectionResult projection;
  RoiBoundsResult bounds;
  DetectionPlan plan;
  std::optional<BoundaryAssessment> uncertainty;
  std::optional<ResolutionDecision> resolution;
  std::string configuration_revision;
  observation::CornerRefinementPolicy corner_refinement = observation::CornerRefinementPolicy::detector_only;
};
struct PlanningEvidence
{
  ProjectionErrorBudget projection_errors;
  ResolutionEvidence previous_quality;
  ResolutionState resolution_state;
  std::vector<PreparedVariant> prepared_variants;
  // 本帧发生了装甲切换或模型不匹配时，不确定性必须加独立 margin。
  // 由 Track/Decider 的真实事件给出，不用默认 true 假装保守。
  bool armor_switch_or_model_mismatch = false;
};
// 仅声明：读取 profile / frame_policy / association / geometry / localization / predictive_roi。
PipelineConfig load_pipeline_config(const std::string & config_path);
// 启动时验证组合：upstream+ROI=true 禁止；corrected 基线也要求新后端和时间/关联配置。
// 缺几何可保留检测采样；不能授予 PnP/ROI 资格。灯条修正不兼容必须显式报错。
std::vector<ConfigIssue> validate_pipeline_config(
  const PipelineConfig & config, const BackendCapabilities & backend);
// 只读查询；corrected+ROI=false 跳过预测裁剪，但保留资格检查和新观测链。
// 不调用 track，不使用未来命中点，不修改 Solver/Target。
PreparedFrame prepare_frame(
  const FrameContext & frame, const core::FrameEligibility & eligibility,
  const Tracker & tracker, const Solver & solver, const SchedulerState & state,
  const PipelineConfig & config, const PlanningEvidence & planning);
// 唯一主相机检测入口，一次预算；无效姿态可以检测，但许可继续随结果传播。
// resolution启用时variants必须非空且匹配已准备资产；禁用则沿用固定输入分支。
DetectionFrame detect_prepared_frame(
  YOLO & detector, const cv::Mat & original_image, const PreparedFrame & prepared,
  PreparedModelPool * variants = nullptr);
}
#endif
