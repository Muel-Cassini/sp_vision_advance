#ifndef AUTO_AIM__ROI__PREDICTOR_HPP
#define AUTO_AIM__ROI__PREDICTOR_HPP
#include "snapshot.hpp"
namespace auto_aim::roi
{
// 复用 core::enumerate_model_armors，不写死四块。
std::vector<ArmorPose> enumerate_candidate_armors(const core::EstimateSnapshot & predicted);
// G3 先验证模型/安装几何，再包所有可投影候选的固定支撑区域，不写死灯条四角。
// 显式本帧姿态，逐点检查深度；无支撑区域回全图，不改 Solver。
ProjectionResult project_candidate_armors(
  const core::EstimateSnapshot & predicted, const Solver & solver,
  const FrameContext & frame, const RoiConfig & config);
// 上下文、最小尺寸、真实漏检时长扩张、裁边与最大面积检查。
// 可见性筛选/时间包络属于 G4，未验证前不能偷偷启用或宣称概率覆盖。
RoiBoundsResult build_roi_bounds(
  const ProjectionResult & projection, const FrameContext & frame,
  Seconds time_since_accepted_observation, const RoiConfig & config);
}
#endif
