#ifndef AUTO_AIM__ROI__FRAME_CONTEXT_HPP
#define AUTO_AIM__ROI__FRAME_CONTEXT_HPP
// V2：时间对齐独立于 ROI 开关，实际定义移到 core。
#include "tasks/auto_aim/core/time_alignment.hpp"
namespace auto_aim::roi
{
using core::TimingCalibration;
using core::make_frame_timing;
using core::make_aligned_pose;
using core::make_frame_context;
}
#endif
