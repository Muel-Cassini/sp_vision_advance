#ifndef AUTO_AIM__RUNTIME__FRAME_PROCESSOR_HPP
#define AUTO_AIM__RUNTIME__FRAME_PROCESSOR_HPP
#include "control.hpp"
#include "tasks/auto_aim/roi/debug.hpp"
#include "tasks/auto_aim/roi/resolution.hpp"
#include "tasks/auto_aim/observation/localizer.hpp"
#include "tasks/auto_aim/observation/initialization.hpp"
#include "tasks/auto_aim/data/session.hpp"
namespace omniperception { class Decider; }

namespace auto_aim::runtime
{
struct RuntimeConfig
{
  roi::PipelineConfig pipeline;
  core::TimingCalibration timing;
  roi::ProjectionErrorBudget projection_errors;
  observation::InitializationConfig initialization;
  ControlPolicy control;
  roi::SampleConfig samples;
  std::optional<data::SessionMetadata> session;
};
struct FrameRequest
{
  core::FrameContext frame;
  std::shared_ptr<const cv::Mat> original_image;
  // 准备、检测、提交、控制全程持有这一不可变版本；禁止逐阶段读取全局新配置。
  std::shared_ptr<const RuntimeConfig> config;
  ControlEnvironment control_environment;
  core::TimePoint processing_time{};
};
// 解析全部审阅节点并返回拥有自身数据的不可变配置；错误明确返回/抛出，不降级吞掉资产问题。
std::shared_ptr<const RuntimeConfig> load_runtime_config(const std::string & config_path);
struct ProcessedFrame
{
  core::FrameKey key;
  core::FrameEligibility eligibility;  // Original decision, including sequence rejection.
  roi::FrameFeedback feedback;
  ControlEligibility control;
  io::Command command{false, false, 0, 0};
  std::optional<core::EstimateSnapshot> estimate;
  std::optional<roi::DebugRecord> debug;
  // 本帧过滤后的最终装甲与目标副本：供上层既有业务（全向决策/ROS 发布）使用，
  // 不复制第二套过滤或跟踪逻辑。
  std::list<Armor> armors;
  std::list<Target> targets;
};
struct DetectionExecutionCounts
{
  unsigned int main_inferences = 0, localizer_inferences = 0, auxiliary_inferences = 0;
};
// 所有帧由本次输入构造反馈；tracking=nullptr时tracker/提交计数为0。
// 不调用Tracker的帧同样必须返回当前FrameKey，禁止复用上一帧反馈。
roi::FrameFeedback finalize_frame_feedback(
  const core::FrameContext & frame, const core::FrameEligibility & eligibility,
  const roi::DetectionPlan & plan, const DetectionExecutionCounts & detection_counts,
  const TrackingFrameResult * tracking);
ProcessedFrame make_skipped_frame_result(
  const core::FrameContext & frame, const core::FrameEligibility & eligibility, roi::Reason reason);
std::vector<roi::ConfigIssue> validate_runtime_config(
  const RuntimeConfig & config, const roi::BackendCapabilities & backend);

class FrameProcessor
{
public:
  FrameProcessor(
    YOLO & detector, Tracker & tracker, Solver & solver, omniperception::Decider & decider,
    Aimer & aimer, Shooter & shooter);
  ~FrameProcessor();
  FrameProcessor(const FrameProcessor &) = delete;
  FrameProcessor & operator=(const FrameProcessor &) = delete;
  // 唯一corrected逐帧编排入口：资格->只读ROI->一次检测->原业务过滤->一次跟踪事务
  // ->本帧反馈/控制->受限采样。未知几何只检测，缺支撑区域仍可合法PnP。
  // 不包装调用原整段track；不在ROI漏检后追加同帧全图推理；不自动发送命令。
  // Startup/frame-boundary preparation; compilation and warm-up are never charged
  // invisibly to a detection frame. Reconfiguration requires this call again.
  std::vector<roi::ConfigIssue> prepare_assets(const RuntimeConfig & config);
  void flush_samples();
  roi::SampleStatistics sample_statistics() const;
  ProcessedFrame process(const FrameRequest & request);
private:
  struct State;
  std::unique_ptr<State> state_;
};
}  // namespace auto_aim::runtime
#endif
