#ifndef AUTO_AIM__RUNTIME__TRACKING_RESULT_HPP
#define AUTO_AIM__RUNTIME__TRACKING_RESULT_HPP
#include <list>
#include <memory>
#include "tasks/auto_aim/core/transaction.hpp"
#include "tasks/auto_aim/observation/association.hpp"
namespace auto_aim { class Target; }

namespace auto_aim::runtime
{
struct TrackingFrameResult
{
  core::FrameKey key;
  core::CommitReceipt commit;
  // 提交后重新导出正式快照，不能转发尚未递增revision的候选后验。
  std::optional<core::EstimateSnapshot> estimate;
  // 独立目标副本，仅供原 Aimer/Shooter 使用，不得别名到正式 target_。
  std::shared_ptr<const std::list<Target>> targets;
  bool found_this_frame = false;
  unsigned int formal_prediction_count = 0;
  std::optional<core::Seconds> pnp_time, association_time, commit_time;
  std::vector<observation::GeometryResolution> geometry_resolutions;
  std::vector<observation::RejectedObservation> rejected_observations;
  std::vector<observation::InnovationStatistics> prior_innovations;
  std::vector<observation::QualityRecord> quality_records;
  std::vector<observation::NoiseDecision> noise_decisions;
};
}  // namespace auto_aim::runtime
#endif
