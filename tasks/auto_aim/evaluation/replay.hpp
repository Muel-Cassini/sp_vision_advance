#ifndef AUTO_AIM__EVALUATION__REPLAY_HPP
#define AUTO_AIM__EVALUATION__REPLAY_HPP
#include <memory>
#include "tasks/auto_aim/data/session.hpp"

namespace auto_aim::evaluation
{
enum class ExperimentPath { upstream, corrected_full, corrected_roi, uncertainty_roi, scheduled_input, calibrated_noise };
enum class ValidationDomain { synthetic, recorded_video, target_hardware, vehicle };
struct ExperimentSpec
{
  ExperimentPath path = ExperimentPath::corrected_full;
  ValidationDomain domain = ValidationDomain::synthetic;
  std::string recording_manifest, independent_annotations;
  std::string weights_key, geometry_catalog_revision, calibration_key, time_mapping_key;
  std::string localization_policy_key, noise_policy_key, association_policy_key, config_key;
  std::string hardware_key, backend_key, model_variant_manifest_key;
  std::vector<std::string> session_keys;
};
struct ExperimentReport
{
  ExperimentSpec experiment;
  std::uint64_t frames = 0, rejected_frames = 0, misses = 0, reacquisitions = 0;
  std::optional<double> first_acquisition_seconds, recovery_seconds;
  std::optional<double> relative_full_detection_retention;
  std::optional<double> labeled_recall, keypoint_error_px, labeled_roi_coverage;
  std::optional<double> end_to_end_p50_ms, end_to_end_p95_ms, end_to_end_p99_ms, switch_peak_ms;
  std::string evidence_key;
};
class ReplayRunner
{
public:
  ReplayRunner();
  ~ReplayRunner();
  ReplayRunner(const ReplayRunner &) = delete;
  ReplayRunner & operator=(const ReplayRunner &) = delete;
  // 每条路径拥有独立Tracker/调度器/控制历史；同一帧不得在同一实例上更新两次。
  ExperimentReport run(const ExperimentSpec & specification);
private:
  struct State;
  std::unique_ptr<State> state_;
};
// C/R除检测视图外固定同一资产/时间/PnP/Q/R/定位/关联策略；G4每次只改变一个因素。
std::vector<std::string> validate_comparison(const ExperimentSpec & baseline, const ExperimentSpec & candidate);
// 无标签的指标保持nullopt；无目标硬件测量不输出硬件P95/P99或切档峰值。
std::string serialize_report(const ExperimentReport & report);
}  // namespace auto_aim::evaluation
#endif
