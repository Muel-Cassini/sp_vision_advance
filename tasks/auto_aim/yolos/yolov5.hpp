#ifndef AUTO_AIM__YOLOV5_HPP
#define AUTO_AIM__YOLOV5_HPP

#include <list>
#include <opencv2/opencv.hpp>
#include <openvino/openvino.hpp>
#include <string>
#include <vector>

#include "tasks/auto_aim/armor.hpp"
#include "tasks/auto_aim/detector.hpp"
#include "tasks/auto_aim/yolo.hpp"

namespace auto_aim
{
class YOLOV5 : public YOLOBase
{
public:
  YOLOV5(const std::string & config_path, bool debug);

  std::list<Armor> detect(const cv::Mat & bgr_img, int frame_count) override;

  // [预测 ROI 框架] 新路径仅声明，不改原 virtual detect，不单独裁切第二次。
  roi::DetectionFrame detect_frame(
    const cv::Mat & original_image, const roi::FrameContext & frame,
    const roi::DetectionPlan & plan, observation::CornerRefinementPolicy refinement);

  std::list<Armor> postprocess(
    double scale, cv::Mat & output, const cv::Mat & bgr_img, int frame_count) override;

private:
  std::string device_, model_path_;
  std::string save_path_, debug_path_;
  bool debug_, use_roi_, use_traditional_;

  const int class_num_ = 13;
  const float nms_threshold_ = 0.3;
  const float score_threshold_ = 0.7;
  double min_confidence_, binary_threshold_;

  ov::Core core_;
  ov::CompiledModel compiled_model_;

  cv::Rect roi_;
  cv::Point2f offset_;
  cv::Mat tmp_img_;

  Detector detector_;
  friend class MultiThreadDetector;
  friend class YOLO;  // 新包装接口复用真实分支后处理，不增加旧虚函数表方法

  bool check_name(const Armor & armor) const;
  bool check_type(const Armor & armor) const;

  cv::Point2f get_center_norm(const cv::Mat & bgr_img, const cv::Point2f & center) const;

  std::list<Armor> parse(double scale, cv::Mat & output, const cv::Mat & bgr_img, int frame_count);

  // 输入已是 640×640；沿用当前模型与 NMS，解码仍为网络坐标。
  roi::NetworkDetections infer_and_decode_frame(const roi::PreparedNetworkInput & input);
  // 恢复原图后按策略修正；仅已匹配旧点定义才允许 legacy_lightbar。
  // detector_only 保留网络真实点，不把检测框四角当物理角点；重算派生几何。
  // 禁止使用带 offset 的 Armor 构造器。
  std::list<Armor> finish_frame_armors(
    const roi::ImageDetections & detections, const cv::Mat & original_image,
    observation::CornerRefinementPolicy refinement);

  void save(const Armor & armor) const;
  void draw_detections(const cv::Mat & img, const std::list<Armor> & armors, int frame_count) const;
  double sigmoid(double x);
};

}  // namespace auto_aim

#endif  //AUTO_AIM__YOLOV5_HPP
