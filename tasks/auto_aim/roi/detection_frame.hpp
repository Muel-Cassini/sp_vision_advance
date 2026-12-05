#ifndef AUTO_AIM__ROI__DETECTION_FRAME_HPP
#define AUTO_AIM__ROI__DETECTION_FRAME_HPP

#include <list>

#include "tasks/auto_aim/armor.hpp"
#include "transform.hpp"
#include "network.hpp"

namespace auto_aim::roi
{
enum class CoordinateStatus { legacy_unchanged, original_image };

struct DetectionFrame
{
  FrameKey key;
  std::list<Armor> armors;
  // corrected 路径必须存在：角点已完成原图修正，类别证据/观测 ID 仍保留。
  // upstream 允许缺省，不能伪造其未保留的 logits 或质量信息。
  std::optional<ImageDetections> evidence;
  // 原路径未提供完整变换时保持 nullopt，不伪造静态 ROI 的变换记录。
  std::optional<FrameTransform> transform;
  DetectionMode executed_mode = DetectionMode::skip;
  Reason reason = Reason::none;
  CoordinateStatus coordinates = CoordinateStatus::legacy_unchanged;
  unsigned int inference_count = 0;
  unsigned int localizer_inference_count = 0;
  // 实际请求的档位；固定全图路径为空，不能用它假装走了 G4。
  std::string requested_variant_key;
};
}  // namespace auto_aim::roi

#endif
