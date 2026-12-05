// M09：异步结果绑定验证。
//
// 本文件**不**实现多线程执行器：接口契约只要求判断一个已完成结果是否
// 属于它自己的 job。旧结果必须使用 job 自己的帧/变换/权重/几何/variant，
// 任何一项不匹配都拒绝，绝不套用当前全局 ROI 或更新旧帧。
#include "network.hpp"

#include <cmath>
#include <opencv2/core.hpp>
#include <string>

namespace auto_aim::roi
{
namespace
{
bool finite(double v) { return std::isfinite(v); }

bool same_size(const ImageSize & a, const ImageSize & b)
{
  return a.width == b.width && a.height == b.height;
}

bool same_frame_key(const FrameKey & a, const FrameKey & b)
{
  return a.stream_epoch == b.stream_epoch && a.frame_id == b.frame_id;
}

// 这里只比较“同一活跃流”的代次，不能把 frame_id 一起比较：
// 迟到的旧 epoch 结果即使帧号相同，也必须先被识别为流重启而不是普通帧不匹配。
bool same_stream(const FrameKey & a, const FrameKey & b)
{
  return a.stream_epoch == b.stream_epoch;
}

bool same_transform(const FrameTransform & a, const FrameTransform & b)
{
  if (!same_frame_key(a.key, b.key)) return false;
  if (!same_size(a.original_size, b.original_size)) return false;
  if (!same_size(a.network_size, b.network_size)) return false;
  if (!same_size(a.resized_size, b.resized_size)) return false;
  if (
    a.crop.x != b.crop.x || a.crop.y != b.crop.y || a.crop.width != b.crop.width ||
    a.crop.height != b.crop.height) {
    return false;
  }
  if (
    a.pad_left != b.pad_left || a.pad_top != b.pad_top || a.pad_right != b.pad_right ||
    a.pad_bottom != b.pad_bottom) {
    return false;
  }
  return std::abs(a.scale_x - b.scale_x) <= 1e-12 && std::abs(a.scale_y - b.scale_y) <= 1e-12;
}

bool detections_finite_and_bound(const NetworkDetections & detections)
{
  for (const auto & detection : detections.detections) {
    if (detection.id == 0) return false;
    if (!finite(detection.confidence)) return false;

    const auto & corners = detection.geometry.corners;
    for (const auto & corner : corners) {
      if (!finite(corner.x) || !finite(corner.y)) return false;
    }
    if (!finite(detection.geometry.box.x) || !finite(detection.geometry.box.y) ||
        !finite(detection.geometry.box.width) || !finite(detection.geometry.box.height)) {
      return false;
    }
    if (!finite(detection.geometry.center.x) || !finite(detection.geometry.center.y)) {
      return false;
    }
  }
  return true;
}

}  // namespace

Reason validate_async_result_binding(
  const AsyncResultEnvelope & result, const InferenceJob & job, FrameKey active_stream_frame)
{
  // ---- 1. job 自身必须先自洽 ----
  if (!same_frame_key(job.plan.key, job.frame.key)) return Reason::frame_mismatch;
  if (!same_frame_key(job.network_input.transform.key, job.frame.key)) {
    return Reason::frame_mismatch;
  }
  if (!job.network_input.bgr_u8_network_image ||
      job.network_input.bgr_u8_network_image->empty()) {
    return Reason::invalid_transform;
  }
  if (!job.original_image || job.original_image->empty()) return Reason::invalid_transform;

  // ---- 2. 流代次：活跃流已经改变，旧 job 的任何结果都不能写回 ----
  if (!same_stream(active_stream_frame, job.frame.key)) {
    return Reason::stream_changed;
  }

  // ---- 3. 帧身份：结果只能属于 job 自己的帧 ----
  // 结果代次不同于 job/活跃流时，这是流重启而不是普通错帧。
  if (!same_stream(result.key, job.frame.key)) return Reason::stream_changed;
  if (!same_frame_key(result.key, job.frame.key)) return Reason::frame_mismatch;
  if (!same_frame_key(result.detections.key, result.key)) return Reason::frame_mismatch;

  // ---- 4. 变换：结果必须复用 job 自己的裁剪，不允许全局当前 ROI ----
  if (!same_transform(result.transform, job.network_input.transform)) {
    return Reason::invalid_transform;
  }

  // ---- 5. 资产/配置/几何/variant 全部绑定 job ----
  if (result.configuration_revision != job.configuration_revision) {
    return Reason::inconsistent_feedback;
  }
  if (result.geometry_catalog_revision != job.geometry.catalog.revision) {
    return Reason::geometry_definition_mismatch;
  }
  if (result.variant_key != job.variant_key) {
    return Reason::unsupported_backend;
  }

  if (job.expected_definition.weights_key.empty() || job.expected_definition.keypoint_definition_key.empty() ||
      result.detections.definition.weights_key != job.expected_definition.weights_key ||
      result.detections.definition.keypoint_definition_key != job.expected_definition.keypoint_definition_key)
    return Reason::geometry_definition_mismatch;

  // ---- 6. 截止时间：完成时间必须可证明在期限内 ----
  if (job.deadline != TimePoint{}) {
    if (result.completed_at == TimePoint{}) return Reason::stale_prior;
    if (result.completed_at > job.deadline) return Reason::stale_prior;
    // 结果不可能在 job 构造之前完成。
    if (result.completed_at < job.frame.timing.image_time) return Reason::stale_prior;
  }

  // ---- 7. 检测内容本身必须有限且带稳定 ID ----
  if (!detections_finite_and_bound(result.detections)) {
    return Reason::invalid_detection_geometry;
  }

  return Reason::none;
}

}  // namespace auto_aim::roi
