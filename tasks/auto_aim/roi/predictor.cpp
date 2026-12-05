#include "predictor.hpp"
#include "crop_bounds.hpp"

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

#include "tasks/auto_aim/core/estimate.hpp"
#include "tasks/auto_aim/solver.hpp"

namespace auto_aim::roi
{
std::vector<ArmorPose> enumerate_candidate_armors(const core::EstimateSnapshot & predicted)
{
  // 复用 core 的实现：它已与 Target 的 h_armor_xyz 逐项一致，
  // 不在这里写第二份"四块装甲"的几何。
  return core::enumerate_model_armors(predicted);
}

ProjectionResult project_candidate_armors(
  const core::EstimateSnapshot & predicted, const Solver & solver, const FrameContext & frame,
  const RoiConfig & config)
{
  ProjectionResult result;
  result.key = frame.key;
  result.target_generation = predicted.target_generation;
  result.geometry_catalog_revision = predicted.model.geometry_catalog_revision;

  // ---- 1. 先验证模型/安装几何 ----
  if (core::validate_estimate(predicted) != core::EstimateFailure::none) {
    result.reason = Reason::invalid_target;
    return result;
  }
  if (predicted.model.geometry.definition_key.empty()) {
    result.reason = Reason::geometry_unconfirmed;
    return result;
  }
  if (!predicted.model.geometry.pitch_rad.has_value()) {
    // 倾角未知就不投影：不拿默认值猜安装姿态。
    result.reason = Reason::geometry_unconfirmed;
    return result;
  }

  const auto candidates = enumerate_candidate_armors(predicted);
  if (candidates.empty()) {
    result.reason = Reason::no_projectable_candidates;
    return result;
  }

  // 深度下限必须有配置；没有就不猜一个"看起来安全"的值。
  if (!config.min_camera_depth_m.has_value()) {
    result.reason = Reason::invalid_configuration;
    return result;
  }

  // ---- 2. 包所有可投影候选的固定支撑区域 ----
  for (std::size_t index = 0; index < candidates.size(); ++index) {
    const auto & pose = candidates[index];

    const auto projected = solver.reproject_armor_checked(
      pose, predicted.model.geometry, frame, *config.min_camera_depth_m);

    if (!projected.has_value()) {
      // 该候选投影失败：记录并继续，不因为一块装甲失败就丢掉其余候选。
      result.rejected_indices.push_back(index);
      continue;
    }

    ProjectedArmor armor;
    armor.model_index = index;
    armor.geometry_key = predicted.model.geometry.definition_key;
    armor.support_points = projected->support_points;
    armor.camera_depth_m = projected->camera_depth_m;
    result.candidates.push_back(std::move(armor));
  }

  if (result.candidates.empty()) {
    result.reason = Reason::invalid_projection;
    return result;
  }

  result.reason = Reason::none;
  return result;
}

RoiBoundsResult build_roi_bounds(
  const ProjectionResult & projection, const FrameContext & frame,
  Seconds time_since_accepted_observation, const RoiConfig & config)
{
  RoiBoundsResult result;
  result.key = frame.key;

  if (projection.candidates.empty()) {
    result.reason = projection.reason != Reason::none ? projection.reason
                                                      : Reason::no_projectable_candidates;
    return result;
  }

  // ---- 1. 联合包围盒：包含**所有**候选的固定支撑点 ----
  // 不能只框"当前瞄准的那一块"：切换装甲时目标会整块跳出 ROI。
  double min_x = std::numeric_limits<double>::max();
  double min_y = std::numeric_limits<double>::max();
  double max_x = std::numeric_limits<double>::lowest();
  double max_y = std::numeric_limits<double>::lowest();
  std::size_t total_points = 0;

  for (const auto & candidate : projection.candidates) {
    for (const auto & point : candidate.support_points) {
      if (!std::isfinite(point.x) || !std::isfinite(point.y)) continue;
      min_x = std::min(min_x, point.x);
      min_y = std::min(min_y, point.y);
      max_x = std::max(max_x, point.x);
      max_y = std::max(max_y, point.y);
      ++total_points;
    }
  }

  if (total_points == 0) {
    result.reason = Reason::invalid_projection;
    return result;
  }

  // ---- 2. padding：必须来自配置 ----
  if (!config.padding_ratio.has_value() || !config.min_padding_px.has_value()) {
    result.reason = Reason::invalid_configuration;
    return result;
  }

  const double width = max_x - min_x;
  const double height = max_y - min_y;
  const double base = std::max(width, height);

  // 真实漏检时长扩张：按**持续时间**而不是帧计数。
  double expansion_px = *config.min_padding_px + base * *config.padding_ratio;
  if (
    config.miss_expansion_px_per_second.has_value() && time_since_accepted_observation.count() > 0) {
    expansion_px +=
      *config.miss_expansion_px_per_second * time_since_accepted_observation.count();
  }

  int x0 = static_cast<int>(std::floor(min_x - expansion_px));
  int y0 = static_cast<int>(std::floor(min_y - expansion_px));
  int x1 = static_cast<int>(std::ceil(max_x + expansion_px));
  int y1 = static_cast<int>(std::ceil(max_y + expansion_px));

  // ---- 3. 裁到图像边界（半开区间）----
  const int image_width = frame.original_size.width;
  const int image_height = frame.original_size.height;
  if (image_width <= 0 || image_height <= 0) {
    result.reason = Reason::empty_image;
    return result;
  }

  const bool fully_outside = x1 <= 0 || y1 <= 0 || x0 >= image_width || y0 >= image_height;
  if (fully_outside) {
    // 投影点全在画面外：ROI 没有意义，回全图。
    result.reason = Reason::invalid_roi;
    return result;
  }

  x0 = std::max(x0, 0);
  y0 = std::max(y0, 0);
  x1 = std::min(x1, image_width);
  y1 = std::min(y1, image_height);

  // ---- 4. 最小尺寸：必要时平移，不能扩张后再截掉所需宽高。 ----
  const auto fitted = fit_minimum_crop(
    {x0, y0, x1-x0, y1-y0}, frame.original_size,
    config.min_crop_size.value_or(ImageSize{1,1}));
  if (!fitted) {
    result.reason = Reason::invalid_roi;
    return result;
  }
  x0 = fitted->x;
  y0 = fitted->y;
  const int final_width = fitted->width;
  const int final_height = fitted->height;

  // ---- 5. 最大面积占比 ----
  if (config.max_crop_area_ratio.has_value()) {
    const double area_ratio = static_cast<double>(final_width) * final_height /
                              (static_cast<double>(image_width) * image_height);
    if (area_ratio > *config.max_crop_area_ratio) {
      // ROI 几乎等于全图：裁切的收益不存在，而且引入边界风险 → 回全图。
      result.reason = Reason::excessive_roi_area;
      return result;
    }
  }

  result.crop = CropRect{x0, y0, final_width, final_height};
  result.reason = Reason::none;
  return result;
}

}  // namespace auto_aim::roi
