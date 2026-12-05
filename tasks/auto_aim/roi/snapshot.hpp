#ifndef AUTO_AIM__ROI__SNAPSHOT_HPP
#define AUTO_AIM__ROI__SNAPSHOT_HPP
#include "config.hpp"
#include "tasks/auto_aim/core/estimate.hpp"
namespace auto_aim { class Tracker; class Solver; }
namespace auto_aim::roi
{
using TrackingSnapshot = core::EstimateSnapshot;
using SnapshotResult = core::EstimateResult;
struct PredictionResult
{
  std::optional<core::EstimateSnapshot> estimate;
  FrameKey key;
  Reason reason = Reason::no_snapshot;
};
// G3：检查观测年龄/代次/时刻/标定/eligibility，以及当前目录中的几何版本和投影资格。
// 未知/已变更几何使旧先验失效并回全图，不能仅靠小协方差启用 ROI。
// 不含 Target 指针，不另写运动方程，不修改正式滤波或观测时间。
PredictionResult predict_to_frame(
  const TrackingSnapshot & snapshot, const FrameContext & frame,
  const core::FrameEligibility & eligibility, const core::GeometryContext & geometry,
  const RoiConfig & config);
}
#endif
