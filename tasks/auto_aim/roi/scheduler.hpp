#ifndef AUTO_AIM__ROI__SCHEDULER_HPP
#define AUTO_AIM__ROI__SCHEDULER_HPP
#include "predictor.hpp"
namespace auto_aim::roi
{
struct SchedulerState
{
  std::optional<FrameKey> last_processed;
  std::optional<TimePoint> last_processed_image_time, last_global_search_time;
  std::optional<TimePoint> last_accepted_observation_time;
  std::optional<std::uint64_t> target_generation;
};
struct DetectionPlan
{
  FrameKey key;
  ExecutionProfile profile = ExecutionProfile::upstream_reference;
  DetectionMode mode = DetectionMode::skip;
  Reason reason = Reason::none;
  // upstream 保持 nullopt，原 use_roi 管理；corrected 路径显式全图/单 ROI。
  std::optional<CropRect> crop;
  ImageSize network_size{640, 640};
  std::string variant_key;  // G3为空；G4必须指向已编译/预热的兼容实例
  unsigned int inference_budget = 0;
};
struct FrameFeedback
{
  FrameKey key;
  TimePoint image_time{};
  ExecutionProfile profile = ExecutionProfile::upstream_reference;
  DetectionMode executed_mode = DetectionMode::skip;
  unsigned int inference_count = 0, tracker_call_count = 0;
  unsigned int formal_prediction_count = 0;
  unsigned int formal_commit_count = 0, initialization_count = 0, reset_count = 0;
  unsigned int auxiliary_inference_count = 0;  // 全向相机另计，不混入主相机一次预算
  unsigned int localizer_inference_count = 0;  // G4额外网络单列，G3必须为0
  std::size_t raw_detection_count = 0, associated_count = 0, committed_observation_count = 0;
  Reason scheduler_issue = Reason::none;
  bool state_update_permitted = false;
  bool skipped = false, found_this_frame = false;
  // 只有成功提交真实观测才续期；拒绝/预测/仅关联成功均不能续期。
  std::optional<TimePoint> last_accepted_observation_time;
  std::string tracker_state;
  std::uint64_t target_generation = 0;
};
struct SchedulerUpdate { SchedulerState state; Reason reason = Reason::none; };
// upstream+ROI=false 才是原路径；corrected+ROI=false 是修正后全图基线。
// corrected 路径首先检查 eligibility；坏姿态回全图也不能恢复更新许可。
DetectionPlan choose_detection_plan(
  ExecutionProfile profile, const FrameContext & frame, const core::FrameEligibility & eligibility,
  const SnapshotResult & snapshot, const RoiBoundsResult & bounds,
  const SchedulerState & state, const RoiConfig & config);
// 有效帧最多一次 track_frame 和一次正式预测，内部多个合法观测可更新。
// 拒绝乱序/预算不符；重捕获换代次。不能用 raw_detection_count 续期。
// localizer_budget: runtime must pass 0 for G3 or the enabled G4 budget.
// nullopt aggregates already-authorized external feedback without granting inference permission.
SchedulerUpdate update_scheduler(
  const SchedulerState & previous, const FrameFeedback & feedback, const RoiConfig & config,
  std::optional<unsigned int> localizer_budget = std::nullopt);
}
#endif
