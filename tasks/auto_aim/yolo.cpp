#include "yolo.hpp"

#include <yaml-cpp/yaml.h>
#include <algorithm>

#include "roi/network.hpp"
#include "yolos/yolo11.hpp"
#include "yolos/yolov5.hpp"
#include "yolos/yolov8.hpp"

namespace auto_aim
{
namespace
{
std::vector<cv::Point2f> to_keypoints(const std::array<core::PixelPoint, 4> & corners)
{
  std::vector<cv::Point2f> keypoints;
  keypoints.reserve(4);
  for (const auto & c : corners) {
    keypoints.emplace_back(static_cast<float>(c.x), static_cast<float>(c.y));
  }
  return keypoints;
}

cv::Rect to_rect(const core::PixelBox & box)
{
  return cv::Rect(cvRound(box.x), cvRound(box.y), cvRound(box.width), cvRound(box.height));
}

// 原业务规则：类别名与类型必须自洽，与两个分支既有实现同义。
bool name_supported(const Armor & armor) { return armor.name != ArmorName::not_armor; }

bool type_supported(const Armor & armor)
{
  return (armor.type == ArmorType::small)
           ? (armor.name != ArmorName::one && armor.name != ArmorName::base)
           : (armor.name != ArmorName::two && armor.name != ArmorName::sentry &&
              armor.name != ArmorName::outpost);
}

// 修正策略是否被该后端接受。不匹配时返回明确原因，不静默换成 detector_only。
roi::Reason check_refinement(
  observation::CornerRefinementPolicy policy, const roi::BackendCapabilities & capabilities)
{
  if (policy == observation::CornerRefinementPolicy::detector_only) return roi::Reason::none;

  if (!capabilities.legacy_lightbar_refinement_supported) {
    return roi::Reason::unsupported_refinement;
  }
  // 无观测定义就无法证明点义匹配，宁可拒绝也不误用旧灯条算法。
  if (
    capabilities.definition.weights_key.empty() ||
    capabilities.definition.keypoint_definition_key.empty()) {
    return roi::Reason::unsupported_refinement;
  }
  return roi::Reason::none;
}

// 由已恢复的原图坐标构造 Armor。offset 必须为零：坐标已恢复，禁止第二次平移。
Armor make_armor(
  const roi::ImageDetection & detection, const std::vector<cv::Point2f> & keypoints,
  const cv::Rect & box)
{
  if (detection.classes.color_id >= 0 && detection.classes.number_id >= 0) {
    return Armor(
      detection.classes.color_id, detection.classes.number_id,
      static_cast<float>(detection.confidence), box, keypoints, cv::Point2f(0, 0));
  }
  return Armor(
    detection.classes.class_id, static_cast<float>(detection.confidence), box, keypoints,
    cv::Point2f(0, 0));
}

}  // namespace

YOLO::YOLO(const std::string & config_path, bool debug)
{
  auto yaml = YAML::LoadFile(config_path);
  auto yolo_name = yaml["yolo_name"].as<std::string>();

  if (yolo_name == "yolov8") {
    yolo_ = std::make_unique<YOLOV8>(config_path, debug);
  }

  else if (yolo_name == "yolo11") {
    yolo_ = std::make_unique<YOLO11>(config_path, debug);
  }

  else if (yolo_name == "yolov5") {
    yolo_ = std::make_unique<YOLOV5>(config_path, debug);
  }

  else {
    throw std::runtime_error("Unknown yolo name: " + yolo_name + "!");
  }
}

std::list<Armor> YOLO::detect(const cv::Mat & img, int frame_count)
{
  return yolo_->detect(img, frame_count);
}

std::list<Armor> YOLO::postprocess(
  double scale, cv::Mat & output, const cv::Mat & bgr_img, int frame_count)
{
  return yolo_->postprocess(scale, output, bgr_img, frame_count);
}

roi::BackendCapabilities YOLO::roi_capabilities() const
{
  // YOLO 是两个分支的 friend，可直接读取其真实配置，无需新增公共接口。
  roi::BackendCapabilities capabilities;

  if (auto * v5 = dynamic_cast<YOLOV5 *>(yolo_.get())) {
    capabilities.yolo_name = "yolov5";
    capabilities.network_size = roi::ImageSize{640, 640};
    capabilities.contextual_crop_supported = true;
    capabilities.definition.weights_key = v5->model_path_;
    capabilities.definition.keypoint_definition_key = "yolov5_four_keypoints_v1";
    // 传统修正是可配置项；关闭时不声明能力。
    capabilities.legacy_lightbar_refinement_supported = v5->use_traditional_;
    return capabilities;
  }

  if (auto * v11 = dynamic_cast<YOLO11 *>(yolo_.get())) {
    capabilities.yolo_name = "yolo11";
    capabilities.network_size = roi::ImageSize{640, 640};
    capabilities.contextual_crop_supported = true;
    capabilities.definition.weights_key = v11->model_path_;
    capabilities.definition.keypoint_definition_key = "yolo11_four_keypoints_sorted_v1";
    // v11 没有经过核实的灯条修正实现，如实声明不支持。
    capabilities.legacy_lightbar_refinement_supported = false;
    return capabilities;
  }

  // v8 等未接入新路径的后端：不声明能力，交由 validate_backend 明确拒绝。
  capabilities.yolo_name = "unsupported";
  return capabilities;
}

roi::DetectionFrame YOLO::detect_frame(
  const cv::Mat & original_image, const roi::FrameContext & frame,
  const roi::DetectionPlan & plan, observation::CornerRefinementPolicy refinement)
{
  if (auto * v5 = dynamic_cast<YOLOV5 *>(yolo_.get())) {
    return v5->detect_frame(original_image, frame, plan, refinement);
  }
  if (auto * v11 = dynamic_cast<YOLO11 *>(yolo_.get())) {
    return v11->detect_frame(original_image, frame, plan, refinement);
  }

  // 未接入一次裁剪/原图恢复路径：显式失败，不以空结果冒充成功。
  roi::DetectionFrame failed;
  failed.key = frame.key;
  failed.executed_mode = roi::DetectionMode::skip;
  failed.reason = roi::Reason::unsupported_backend;
  return failed;
}

roi::DetectionFrame YOLO::finish_decoded_frame(
  const roi::NetworkDetections & decoded, const roi::FrameTransform & transform,
  const cv::Mat & original_image, observation::CornerRefinementPolicy refinement)
{
  const auto capabilities = roi_capabilities();

  roi::DetectionFrame result;
  result.key = transform.key;
  result.transform = transform;
  result.coordinates = roi::CoordinateStatus::original_image;
  result.executed_mode = roi::DetectionMode::full_search;

  if (capabilities.yolo_name == "unsupported") {
    result.reason = roi::Reason::unsupported_backend;
    result.executed_mode = roi::DetectionMode::skip;
    return result;
  }

  const roi::Reason policy_reason = check_refinement(refinement, capabilities);
  if (policy_reason != roi::Reason::none) {
    // 策略不被支持时整帧拒绝，不静默退回另一种策略。
    result.reason = policy_reason;
    result.executed_mode = roi::DetectionMode::skip;
    return result;
  }

  // 只恢复一次：此后全部是原图坐标。
  const auto restored = roi::restore_to_original(decoded, transform);
  if (!restored.detections.has_value()) {
    result.reason = restored.reason;
    result.executed_mode = roi::DetectionMode::skip;
    return result;
  }

  // 证据保留恢复后的原图结果（含原始角点与类别），与最终 Armor 按 ID 对应。
  result.evidence = restored.detections;

  if (auto * v5 = dynamic_cast<YOLOV5 *>(yolo_.get()))
    result.armors = v5->finish_frame_armors(*restored.detections, original_image, refinement);
  else if (auto * v11 = dynamic_cast<YOLO11 *>(yolo_.get()))
    result.armors = v11->finish_frame_armors(*restored.detections, original_image, refinement);

  auto & evidence = result.evidence->detections;
  evidence.erase(std::remove_if(evidence.begin(), evidence.end(), [&](const auto & detection) {
    return std::none_of(result.armors.begin(), result.armors.end(), [&](const auto & armor) {
      return armor.observation_id && *armor.observation_id == detection.id;
    });
  }), evidence.end());
  result.reason = roi::Reason::none;
  return result;
}

}  // namespace auto_aim
