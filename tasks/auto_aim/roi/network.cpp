#include "network.hpp"

#include <algorithm>
#include <opencv2/opencv.hpp>

namespace auto_aim::roi
{
namespace
{
// 与 transform.cpp 保持一致：补边区的"检测"不是原图内容的响应。
bool crop_inside(const CropRect & crop, const ImageSize & size)
{
  return crop.width > 0 && crop.height > 0 && crop.x >= 0 && crop.y >= 0 &&
         crop.x + crop.width <= size.width && crop.y + crop.height <= size.height;
}

}  // namespace

NetworkInputResult prepare_network_input(
  const cv::Mat & original_image, const FrameContext & frame, const DetectionPlan & plan)
{
  NetworkInputResult result;

  if (original_image.empty()) {
    result.reason = Reason::empty_image;
    return result;
  }
  if (plan.key.stream_epoch != frame.key.stream_epoch || plan.key.frame_id != frame.key.frame_id) {
    result.reason = Reason::frame_mismatch;
    return result;
  }
  if (!plan.crop.has_value()) {
    // 只有 upstream 参考路径可以没有显式裁剪，那条路径由原 use_roi_ 管理。
    result.reason = plan.profile == ExecutionProfile::upstream_reference ? Reason::upstream_profile
                                                                        : Reason::invalid_roi;
    return result;
  }

  // 原图尺寸必须与帧记录一致，否则恢复会按错的尺寸归一化。
  if (frame.original_size.width != original_image.cols ||
      frame.original_size.height != original_image.rows) {
    result.reason = Reason::invalid_roi;
    return result;
  }

  const auto & crop = *plan.crop;
  if (!crop_inside(crop, frame.original_size)) {
    // 推理前就报失败；越界区域不夹紧，由上层改为全图重新规划。
    result.reason = Reason::invalid_roi;
    return result;
  }

  const int network_w = plan.network_size.width;
  const int network_h = plan.network_size.height;
  if (network_w <= 0 || network_h <= 0) {
    result.reason = Reason::invalid_configuration;
    return result;
  }

  // 只裁一次：直接引用原图的 ROIs，不复制出中间图像。
  const cv::Mat cropped = original_image(cv::Rect(crop.x, crop.y, crop.width, crop.height));

  // 沿用现有缩放/右下补黑方式，保持 u8 BGR；RGB/f32/255 由 OpenVINO 预处理完成，
  // 此处绝不重复归一化。
  const double scale = std::min(
    static_cast<double>(network_w) / cropped.cols, static_cast<double>(network_h) / cropped.rows);
  const int resized_w = std::max(1, static_cast<int>(cropped.cols * scale));
  const int resized_h = std::max(1, static_cast<int>(cropped.rows * scale));
  if (resized_w > network_w || resized_h > network_h) {
    result.reason = Reason::invalid_transform;
    return result;
  }

  auto canvas = std::make_shared<cv::Mat>(network_h, network_w, CV_8UC3, cv::Scalar(0, 0, 0));
  cv::resize(cropped, (*canvas)(cv::Rect(0, 0, resized_w, resized_h)), {resized_w, resized_h});

  // padding 由实际整数 resize 结果导出，与 transform 用的是同一份事实。
  const std::array<int, 4> padding = {
    0, 0, network_w - resized_w, network_h - resized_h};

  const auto transform_result = make_frame_transform(
    frame, plan, ImageSize{resized_w, resized_h}, padding);
  if (!transform_result.transform.has_value()) {
    result.reason = transform_result.reason;
    return result;
  }

  PreparedNetworkInput prepared;
  // shared_ptr 拥有像素：不引用局部 Mat 的 data，活到同步 infer 结束。
  prepared.bgr_u8_network_image = canvas;
  prepared.transform = *transform_result.transform;

  result.input = std::move(prepared);
  result.reason = Reason::none;
  return result;
}

std::vector<ConfigIssue> validate_backend(
  ExecutionProfile profile, const RoiConfig & config, const BackendCapabilities & capabilities)
{
  std::vector<ConfigIssue> issues;

  if (profile == ExecutionProfile::upstream_reference && !config.enabled) return issues;

  // 固定输入尺寸是第一阶段的实际约束；后端声明的尺寸必须与配置一致。
  if (
    capabilities.network_size.width != config.fixed_network_size.width ||
    capabilities.network_size.height != config.fixed_network_size.height) {
    issues.push_back(
      {"predictive_roi.fixed_network_size",
       "backend network size does not match the configured fixed input size"});
  }
  if (capabilities.yolo_name != "yolov5" && capabilities.yolo_name != "yolo11") {
    issues.push_back({"predictive_roi.backend", "backend does not declare a yolo name"});
  }
  // 观测定义必须绑定实际权重与关键点语义，否则类别证据无法与几何对应。
  if (capabilities.definition.weights_key.empty()) {
    issues.push_back({"predictive_roi.backend", "backend does not declare a weights key"});
  }
  if (capabilities.definition.keypoint_definition_key.empty()) {
    issues.push_back(
      {"predictive_roi.backend", "backend does not declare a keypoint definition key"});
  }

  // corrected 基线即使 ROI=false 也走新路径，需要后端支持上下文裁剪。
  const bool needs_crop =
    profile == ExecutionProfile::corrected_baseline || config.enabled;
  if (needs_crop && !capabilities.contextual_crop_supported) {
    issues.push_back(
      {"predictive_roi.backend",
       "corrected profile requires contextual crop support; refusing to silently fall back"});
  }

  return issues;
}

}  // namespace auto_aim::roi
