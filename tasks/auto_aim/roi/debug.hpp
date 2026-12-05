#ifndef AUTO_AIM__ROI__DEBUG_HPP
#define AUTO_AIM__ROI__DEBUG_HPP

#include "pipeline.hpp"
#include "tasks/auto_aim/core/transaction.hpp"
#include "tasks/auto_aim/data/session.hpp"

namespace auto_aim::roi
{
struct StageTimings
{
  // 未测量保持 nullopt；不要将未执行阶段的耗时伪报为 0ms。
  std::optional<Seconds> snapshot;
  std::optional<Seconds> prediction_projection;
  std::optional<Seconds> scheduling;
  std::optional<Seconds> preprocessing;
  std::optional<Seconds> inference;
  std::optional<Seconds> detection_total;
  std::optional<Seconds> decoding_restore;
  std::optional<Seconds> localization;
  std::optional<Seconds> uncertainty_bounds;
  std::optional<Seconds> resolution_selection;
  std::optional<Seconds> pnp;
  std::optional<Seconds> association;
  std::optional<Seconds> state_commit;
  std::optional<Seconds> tracker;
  std::optional<Seconds> aimer_shooter;
  std::optional<Seconds> total;
};

struct DebugRecord
{
  FrameContext frame;
  core::FrameEligibility eligibility;
  ExecutionProfile profile = ExecutionProfile::upstream_reference;
  // U/C/R 对照必须固定权重/标定，并标记修复、关联与 ROI 策略版本。
  std::string weights_key, baseline_revision, association_revision, roi_revision;
  std::string geometry_catalog_revision;
  core::GeometryUse geometry_use = core::GeometryUse::deployment;
  core::GeometryPolicy geometry_policy = core::GeometryPolicy::require_confirmed;
  observation::CornerRefinementPolicy corner_refinement = observation::CornerRefinementPolicy::detector_only;
  // 序列化所选几何/点定义/证据版本及拒绝原因；未知不是默认旧模型。
  std::vector<observation::GeometryResolution> geometry_resolutions;
  DetectionPlan plan;
  std::optional<FrameTransform> transform;
  std::optional<Seconds> image_age;
  std::optional<Seconds> prior_age;
  std::optional<Seconds> observation_age;
  std::optional<Seconds> control_output_observation_age;
  std::vector<observation::InnovationStatistics> prior_innovations;
  std::vector<observation::RejectedObservation> rejected_observations;
  std::vector<observation::QualityRecord> quality_records;
  std::vector<observation::NoiseDecision> noise_decisions;
  std::optional<BoundaryAssessment> uncertainty;
  std::optional<ResolutionDecision> resolution;
  std::optional<core::CommitReceipt> commit;
  std::string configuration_revision, session_key;
  std::optional<Seconds> input_switch_time;
  FrameFeedback feedback;
  StageTimings timings;
};

// 原图上画候选装甲、ROI、真实检测角点；输入只读，返回独立调试图。
cv::Mat draw_overlay(
  const cv::Mat & original_image, const PreparedFrame & prepared,
  const DetectionFrame & detections, const DebugRecord & record);

// JSONL 每行绑定 frame_id，包含模式/原因、时间语义、年龄、预算和阶段耗时。
// 本函数只序列化；调用者决定输出路径、频率和文件轮转。
std::string serialize_record(const DebugRecord & record);
struct SampleStatistics
{
  std::uint64_t buffered_bytes = 0, buffered_frames = 0, disk_bytes = 0, saved_events = 0;
  std::uint64_t dropped_frames = 0, dropped_events = 0;
};

class SampleCollector
{
public:
  explicit SampleCollector(const SampleConfig & config, const data::SessionMetadata & session);
  ~SampleCollector();
  SampleCollector(const SampleCollector &) = delete;
  SampleCollector & operator=(const SampleCollector &) = delete;
  // 有界事件缓存：原图 + 元数据；覆盖漏检、冲突、低置信度、失锁前后。
  // 预测不是标签，禁用时不保存；总字节数和事件数达到上限后停止采集。
  void consider(
    const cv::Mat & original_image, const DetectionFrame & detections,
    const DebugRecord & record);
  void flush();
  SampleStatistics statistics() const;

private:
  struct State;
  // 析构函数在实现文件中定义，届时 State 为完整类型。
  std::unique_ptr<State> state_;
};
}  // namespace auto_aim::roi

#endif
