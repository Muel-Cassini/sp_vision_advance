#ifndef AUTO_AIM__YOLO_HPP
#define AUTO_AIM__YOLO_HPP

#include <opencv2/opencv.hpp>

#include "armor.hpp"
#include "roi/detection_frame.hpp"

namespace auto_aim
{
class YOLOBase
{
public:
  virtual ~YOLOBase() = default;
  virtual std::list<Armor> detect(const cv::Mat & img, int frame_count) = 0;

  virtual std::list<Armor> postprocess(
    double scale, cv::Mat & output, const cv::Mat & bgr_img, int frame_count) = 0;
};

class YOLO
{
public:
  YOLO(const std::string & config_path, bool debug = true);

  std::list<Armor> detect(const cv::Mat & img, int frame_count = -1);

  // [预测 ROI 框架] 仅声明，尚未实现或接入；既有 detect 和虚函数表均不改。
  // 原图 + 单个裁剪计划：禁止再次应用 use_roi_/offset_。
  // 一次裁切/缩放/补边/推理；按实际尺寸生成 FrameTransform，并只恢复一次坐标。
  // 保持分支真实标签/NMS；角点修正由显式策略选择，在恢复后的原图上执行。
  // legacy_lightbar 仅用于匹配的旧特征；未知点阵屏不自动运行旧灯条修正。
  // YOLOBase 分派接口必须与 v5/v11 实现一起补齐；不以空结果冒充不支持的后端。
  roi::DetectionFrame detect_frame(
    const cv::Mat & original_image, const roi::FrameContext & frame,
    const roi::DetectionPlan & plan, observation::CornerRefinementPolicy refinement);
  roi::BackendCapabilities roi_capabilities() const;
  // G4模型池返回网络坐标后仍走同一恢复/真实分支后处理；不修改原虚函数表。
  roi::DetectionFrame finish_decoded_frame(
    const roi::NetworkDetections & decoded, const roi::FrameTransform & transform,
    const cv::Mat & original_image, observation::CornerRefinementPolicy refinement);

  std::list<Armor> postprocess(
    double scale, cv::Mat & output, const cv::Mat & bgr_img, int frame_count);

private:
  std::unique_ptr<YOLOBase> yolo_;
};

}  // namespace auto_aim

#endif  // AUTO_AIM__YOLO_HPP
