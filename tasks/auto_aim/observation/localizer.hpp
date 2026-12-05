#ifndef AUTO_AIM__OBSERVATION__LOCALIZER_HPP
#define AUTO_AIM__OBSERVATION__LOCALIZER_HPP
#include <memory>
#include "types.hpp"
namespace cv { class Mat; }

namespace auto_aim::observation
{
struct LocalizerAsset
{
  std::string model_path, output_layout_key;
  core::ObservationDefinition definition;
  core::ImageSize input_size;
};
struct LocalizationConfig
{
  bool enabled = false;
  std::optional<LocalizerAsset> asset;
  std::optional<unsigned int> maximum_inferences_per_frame;
};
struct LocalizerPreparation
{
  std::vector<std::int64_t> input_shape;
  std::vector<std::vector<std::int64_t>> output_shapes;
  bool compiled = false, warmed_up = false, keypoint_mapping_verified = false;
};
struct LocalizationResult
{
  ImageDetections detections;
  unsigned int inference_count = 0;
  std::vector<RejectedObservation> rejected;
};
class PreparedKeypointLocalizer
{
public:
  PreparedKeypointLocalizer();
  ~PreparedKeypointLocalizer();
  PreparedKeypointLocalizer(const PreparedKeypointLocalizer &) = delete;
  PreparedKeypointLocalizer & operator=(const PreparedKeypointLocalizer &) = delete;
  LocalizerPreparation prepare(const LocalizerAsset & asset);
  // G4备选：原图局部定位，保留observation_id，明确输出物点ID/定义并恢复原图。
  // 仅真实点输出，不能以预测补点；预算耗尽明确拒绝/保留原证据，不制造定位成功。
  LocalizationResult refine(
    const cv::Mat & original_image, const ImageDetections & candidates, unsigned int inference_budget);
private:
  struct State;
  std::unique_ptr<State> state_;
};
// 缺模型/点义/预热或额外推理预算时不可启用；与旧灯条修正不可隐式叠加。
std::vector<std::string> validate_localizer_assets(
  const LocalizationConfig & config, const LocalizerPreparation & prepared,
  CornerRefinementPolicy refinement);
}  // namespace auto_aim::observation
#endif
