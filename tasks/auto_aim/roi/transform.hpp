#ifndef AUTO_AIM__ROI__TRANSFORM_HPP
#define AUTO_AIM__ROI__TRANSFORM_HPP

#include "scheduler.hpp"
#include "tasks/auto_aim/observation/types.hpp"

namespace cv { class Mat; }

namespace auto_aim::roi
{
observation::ImageDetections filter_image_detections(const observation::ImageDetections &, float score_threshold, float nms_threshold);
// 唯一结构定义在 core，以便单条观测也能携带自己的输入变换；
// roi 保留既有名字，不改变调用方签名。
using FrameTransform = core::FrameTransform;

// 网络/原图类型在 observation 唯一定义，额外保留类别证据、点质量和稳定观测 ID。
using observation::DetectionGeometry;
using observation::NetworkDetection;
using observation::ImageDetection;
using observation::NetworkDetections;
using observation::ImageDetections;

struct TransformResult
{
  std::optional<FrameTransform> transform;
  Reason reason = Reason::none;
};

struct RestoreResult
{
  std::optional<ImageDetections> detections;
  Reason reason = Reason::none;
};

// 由真实预处理尺寸建立变换；上游不能用另一次 resize 推算它。
// 核对 crop、resized_size 和四侧 padding 恰好覆盖实际输入张量。
TransformResult make_frame_transform(
  const FrameContext & frame, const DetectionPlan & plan,
  ImageSize actual_resized_size, std::array<int, 4> padding_left_top_right_bottom);

// 只接受 NetworkDetections，返回不同类型，防止重复 offset/逆变换。
// x_raw=(x_net-pad_left)/scale_x+crop.x，y 同理。
// 四角点、框、中心统一恢复；center_normalized 使用 original_size。
// 权重/关键点定义随批次传播，不因裁剪改变；后续物理点适配只能解释真实恢复后的点。
// 检查 frame_id、有限值和 padding 中的伪检测；不夹紧角点来掩盖越界。
// 不匹配的 frame_id/非法变换返回带原因的失败；成功但零检测与失败分开表示。
RestoreResult restore_to_original(
  const NetworkDetections & network_detections, const FrameTransform & transform);

// 保持每个分支自己的输出解释和关键点顺序；仅解码为网络坐标，不做 offset。
NetworkDetections decode_yolov5_output(const cv::Mat & output, FrameKey key);
NetworkDetections decode_yolo11_output(const cv::Mat & output, FrameKey key);
}  // namespace auto_aim::roi

#endif
