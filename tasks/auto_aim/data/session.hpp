#ifndef AUTO_AIM__DATA__SESSION_HPP
#define AUTO_AIM__DATA__SESSION_HPP
#include "tasks/auto_aim/core/frame.hpp"

namespace auto_aim::data
{
enum class DatasetSplit { unassigned, training, validation, test };
enum class AnnotationStatus { unannotated, independently_reviewed };
enum class SampleTrigger { miss, low_score, class_conflict, rejected_pose, lost, reacquired, periodic_full };
struct SessionMetadata
{
  std::string session_key, camera_key, geometry_evidence_key;
  DatasetSplit split = DatasetSplit::unassigned;
};
struct SampleManifestEntry
{
  core::FrameKey key;
  SessionMetadata session;
  std::vector<SampleTrigger> triggers;
  std::string original_image_path, original_hash, metadata_path;
  std::vector<std::string> derived_crop_paths;
  // 采集器固定写unannotated；人工/独立标注流程另行创建带来源的标注记录。
  AnnotationStatus annotation = AnnotationStatus::unannotated;
};
struct SessionSplitPlan { std::vector<SessionMetadata> sessions; std::string revision; };
// 拍摄场次先分组再生成裁剪/增强。原图、相邻帧及其派生ROI不能跨split。
std::vector<std::string> validate_session_split(
  const SessionSplitPlan & plan, const std::vector<SampleManifestEntry> & samples);
// 后续训练保留全图和扰动ROI；只生成来源清单契约，不包含训练/伪标签算法。
SampleManifestEntry make_derived_crop_manifest(
  const SampleManifestEntry & original, const std::vector<std::string> & derived_paths);
}  // namespace auto_aim::data
#endif
