// M09 验收：g4_localizer_asset_and_budget_gate
//
// 缺模型/物点定义/张量映射/预热/额外预算不可启用；保留 observation_id
// 与原图坐标；预算耗尽明确拒绝；不得与 legacy_lightbar 隐式叠加。
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

#include <opencv2/opencv.hpp>

#include "tasks/auto_aim/observation/localizer.hpp"

namespace
{
int g_checks = 0;
int g_failures = 0;

void check(bool ok, const std::string & what)
{
  ++g_checks;
  if (!ok) {
    ++g_failures;
    std::printf("FAIL %s\n", what.c_str());
  }
}

using namespace auto_aim;

observation::LocalizerAsset make_asset(const std::string & path, const std::string & layout)
{
  observation::LocalizerAsset asset;
  asset.model_path = path;
  asset.output_layout_key = layout;
  asset.definition.weights_key = "localizer_weights_v1";
  asset.definition.keypoint_definition_key = "localizer_4corners_v1";
  asset.input_size = core::ImageSize{640, 640};
  return asset;
}

observation::LocalizationConfig make_config(const observation::LocalizerAsset & asset)
{
  observation::LocalizationConfig config;
  config.enabled = true;
  config.asset = asset;
  config.maximum_inferences_per_frame = 4;
  return config;
}

observation::LocalizerPreparation good_preparation()
{
  observation::LocalizerPreparation prepared;
  prepared.input_shape = {1, 3, 640, 640};
  prepared.output_shapes = {{1, 8}};
  prepared.compiled = true;
  prepared.warmed_up = true;
  prepared.keypoint_mapping_verified = true;
  return prepared;
}

observation::ImageDetections make_candidates()
{
  observation::ImageDetections batch;
  batch.key = core::FrameKey{2, 9};
  batch.definition.weights_key = "detector_weights_v1";
  batch.definition.keypoint_definition_key = "detector_4corners_v1";

  observation::ImageDetection detection;
  detection.id = 41;
  detection.confidence = 0.9;
  detection.geometry.corners = {
    core::PixelPoint{100, 100}, core::PixelPoint{160, 100}, core::PixelPoint{160, 160},
    core::PixelPoint{100, 160}};
  detection.geometry.box = core::PixelBox{100, 100, 60, 60};
  detection.geometry.center = core::PixelPoint{130, 130};
  detection.center_normalized = core::PixelPoint{130.0 / 1440.0, 130.0 / 1080.0};
  batch.detections.push_back(detection);
  return batch;
}

}  // namespace

int main()
{
  const std::string root = M09_REPOSITORY_ROOT;

  std::printf("1) disabled localizer has no asset requirement\n");
  {
    observation::LocalizationConfig disabled;
    check(
      observation::validate_localizer_assets(
        disabled, observation::LocalizerPreparation{}, observation::CornerRefinementPolicy::detector_only)
        .empty(),
      "a disabled localizer is valid without assets");
  }

  std::printf("2) enabled without a prepared compatible asset is refused\n");
  {
    observation::LocalizationConfig no_asset;
    no_asset.enabled = true;
    no_asset.maximum_inferences_per_frame = 4;
    check(
      !observation::validate_localizer_assets(
        no_asset, good_preparation(), observation::CornerRefinementPolicy::detector_only)
         .empty(),
      "an enabled localizer without an asset is refused");

    const auto config = make_config(make_asset(
      root + "/assets/yolo11.xml", "normalized_keypoints_v1"));
    check(
      !observation::validate_localizer_assets(
        config, observation::LocalizerPreparation{}, observation::CornerRefinementPolicy::detector_only)
         .empty(),
      "an enabled localizer without a compiled/warmed instance is refused");

    auto no_mapping = good_preparation();
    no_mapping.keypoint_mapping_verified = false;
    check(
      !observation::validate_localizer_assets(
        config, no_mapping, observation::CornerRefinementPolicy::detector_only)
         .empty(),
      "an unverified keypoint tensor mapping is refused");

    auto no_warmup = good_preparation();
    no_warmup.warmed_up = false;
    check(
      !observation::validate_localizer_assets(
        config, no_warmup, observation::CornerRefinementPolicy::detector_only)
         .empty(),
      "a non-warmed localizer is refused");

    auto bad_input = good_preparation();
    bad_input.input_shape = {1, 3, 320, 320};
    check(
      !observation::validate_localizer_assets(
        config, bad_input, observation::CornerRefinementPolicy::detector_only)
         .empty(),
      "an input tensor that disagrees with the declared size is refused");

    auto bad_output = good_preparation();
    bad_output.output_shapes = {{1, 50, 8400}};
    check(
      !observation::validate_localizer_assets(
        config, bad_output, observation::CornerRefinementPolicy::detector_only)
         .empty(),
      "an output that is not an 8/9-value keypoint tensor is refused");
  }

  std::printf("3) budget and corner-source conflicts are explicit\n");
  {
    const auto config = make_config(make_asset(
      root + "/assets/yolo11.xml", "normalized_keypoints_v1"));
    const auto prepared = good_preparation();
    check(
      observation::validate_localizer_assets(
        config, prepared, observation::CornerRefinementPolicy::detector_only)
        .empty(),
      "a complete synthetic preparation passes validation");

    check(
      !observation::validate_localizer_assets(
        config, prepared, observation::CornerRefinementPolicy::legacy_lightbar)
         .empty(),
      "localizer + legacy_lightbar is refused instead of stacked");

    auto no_budget = config;
    no_budget.maximum_inferences_per_frame.reset();
    check(
      !observation::validate_localizer_assets(
        no_budget, prepared, observation::CornerRefinementPolicy::detector_only)
         .empty(),
      "an enabled localizer without a per-frame budget is refused");

    auto zero_budget = config;
    zero_budget.maximum_inferences_per_frame = 0;
    check(
      !observation::validate_localizer_assets(
        zero_budget, prepared, observation::CornerRefinementPolicy::detector_only)
         .empty(),
      "a zero per-frame budget is refused");

    auto undefined_asset = make_asset(root + "/assets/yolo11.xml", "normalized_keypoints_v1");
    undefined_asset.definition = core::ObservationDefinition{};
    const auto undefined_config = make_config(undefined_asset);
    check(
      !observation::validate_localizer_assets(
        undefined_config, prepared, observation::CornerRefinementPolicy::detector_only)
         .empty(),
      "an asset without weights/keypoint binding is refused");

    auto unknown_layout = make_asset(root + "/assets/yolo11.xml", "opaque_output_layout");
    const auto unknown_config = make_config(unknown_layout);
    check(
      !observation::validate_localizer_assets(
        unknown_config, prepared, observation::CornerRefinementPolicy::detector_only)
         .empty(),
      "an output layout without explicit coordinate semantics is refused");
  }

  std::printf("4) real models that do not expose keypoint tensors stay unavailable\n");
  {
    observation::PreparedKeypointLocalizer localizer;
    const auto normalized = make_asset(root + "/assets/yolo11.xml", "normalized_keypoints_v1");
    const auto preparation = localizer.prepare(normalized);

    check(!preparation.compiled, "the detector model is not accepted as a localizer");
    check(!preparation.warmed_up, "and is not warmed up as a localizer");
    check(!preparation.keypoint_mapping_verified, "and has no keypoint mapping");

    const auto config = make_config(normalized);
    check(
      !observation::validate_localizer_assets(
        config, preparation, observation::CornerRefinementPolicy::detector_only)
         .empty(),
      "the unprepared real detector cannot be enabled as a localizer");

    observation::PreparedKeypointLocalizer missing;
    const auto missing_prep = missing.prepare(make_asset(
      root + "/assets/does-not-exist.xml", "normalized_keypoints_v1"));
    check(!missing_prep.compiled, "a missing model path is not silently accepted");
  }

  std::printf("5) refine without a ready instance keeps the original evidence\n");
  {
    observation::PreparedKeypointLocalizer localizer;
    const auto candidates = make_candidates();
    const cv::Mat image(1080, 1440, CV_8UC3, cv::Scalar(0, 0, 0));

    const auto result = localizer.refine(image, candidates, 4);
    check(result.detections.detections.size() == candidates.detections.size(), "detections are kept");
    check(result.detections.detections[0].id == 41, "the observation id is preserved");
    check(
      result.detections.detections[0].geometry.corners[0].x == 100.0,
      "the original corner is preserved, not replaced by a prediction");
    check(result.inference_count == 0, "no inference is claimed when not ready");
    check(!result.rejected.empty(), "the rejection is explicit");
    check(
      result.rejected[0].reason == observation::Rejection::unsupported_refinement,
      "the rejection reason is unsupported_refinement");

    const auto empty_result = localizer.refine(cv::Mat{}, candidates, 4);
    check(!empty_result.rejected.empty(), "an empty image is rejected");
    check(
      empty_result.rejected[0].reason == observation::Rejection::invalid_geometry,
      "an empty image keeps an explicit geometry reason");

    const auto zero_budget = localizer.refine(image, candidates, 0);
    check(zero_budget.inference_count == 0, "a zero budget performs no inference");
    check(!zero_budget.rejected.empty(), "a zero budget is rejected");
  }

  std::printf("checks=%d failures=%d\n", g_checks, g_failures);
  return g_failures == 0 ? 0 : 1;
}
