#ifndef AUTO_AIM__ROI__NETWORK_HPP
#define AUTO_AIM__ROI__NETWORK_HPP

#include <memory>

#include "transform.hpp"

namespace auto_aim::roi
{
struct BackendCapabilities
{
  std::string yolo_name;
  ImageSize network_size;
  bool contextual_crop_supported = false;
  core::ObservationDefinition definition;
  bool legacy_lightbar_refinement_supported = false;
};

struct PreparedNetworkInput
{
  // 预处理输出拥有数据，活到同步 infer 完成；不引用临时局部 Mat 的 data。
  std::shared_ptr<const cv::Mat> bgr_u8_network_image;
  FrameTransform transform;
};

struct NetworkInputResult
{
  std::optional<PreparedNetworkInput> input;
  Reason reason = Reason::none;
};

// 后续异步任务的所有权契约；本轮无异步执行函数，不假装已接入。
// 任务同时拥有原图和网络输入，完成前不得复用输入槽位；旧结果用自己的变换。
struct InferenceJob
{
  FrameContext frame;
  DetectionPlan plan;
  PreparedNetworkInput network_input;
  std::shared_ptr<const cv::Mat> original_image;
  TimePoint deadline{};
  core::GeometryContext geometry;
  core::ObservationDefinition expected_definition; // actual prepared backend/variant identity, frozen with job
  std::string configuration_revision, variant_key;
};
struct AsyncResultEnvelope
{
  FrameKey key;
  FrameTransform transform;
  NetworkDetections detections;
  std::string configuration_revision, geometry_catalog_revision, variant_key;
  TimePoint completed_at{};
};
// 仅后续异步契约：帧/流/变换/资产/截止时间都绑定自己的job；不使用当前全局ROI。
Reason validate_async_result_binding(
  const AsyncResultEnvelope & result, const InferenceJob & job, FrameKey active_stream_frame);

// 从原图按计划裁切一次，复用现有缩放/右下补黑方式，保持 u8 NHWC BGR。
// RGB/f32/255 的转换仍由对应 OpenVINO PrePostProcessor 完成，不能重复归一化。
// 无效 crop 在推理前报告失败；上层可在一次预算内改用全图。
NetworkInputResult prepare_network_input(
  const cv::Mat & original_image, const FrameContext & frame, const DetectionPlan & plan);

// corrected profile 即使 ROI=false 也需要新路径；缺少支持时启动阶段报错。
// 不静默改成另一套权重或假装已完成 YOLOv8/异步路径。
std::vector<ConfigIssue> validate_backend(
  ExecutionProfile profile, const RoiConfig & config, const BackendCapabilities & capabilities);
}  // namespace auto_aim::roi

#endif
