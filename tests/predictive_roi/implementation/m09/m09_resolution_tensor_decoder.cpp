// M09 验收：g4_resolution_missing_assets_disabled / g4_resolution_tensor_decoder_shapes
//
// 真实 OpenVINO 模型：assets/yolov5.xml 与 assets/yolo11.xml。
// 只验证真实张量形状、解码条数与门控；零输入推理不证明检测精度。
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

#include <opencv2/opencv.hpp>

#include "tasks/auto_aim/roi/resolution.hpp"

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

auto_aim::core::ObservationDefinition definition(const std::string & weights, const std::string & kp)
{
  auto_aim::core::ObservationDefinition d;
  d.weights_key = weights;
  d.keypoint_definition_key = kp;
  return d;
}

auto_aim::roi::ModelVariantAsset asset(
  const std::string & key, const std::string & path, const std::string & layout,
  int size, const std::string & weights, const std::string & kp)
{
  auto_aim::roi::ModelVariantAsset a;
  a.variant_key = key;
  a.model_path = path;
  a.semantic_weights_key = weights;
  a.output_layout_key = layout;
  a.definition = definition(weights, kp);
  a.input_size = auto_aim::core::ImageSize{size, size};
  return a;
}

auto_aim::roi::PreparedNetworkInput make_input(
  const auto_aim::core::FrameKey & key, int size)
{
  auto image = std::make_shared<cv::Mat>(size, size, CV_8UC3, cv::Scalar(0, 0, 0));

  auto_aim::roi::FrameTransform transform;
  transform.key = key;
  transform.original_size = auto_aim::core::ImageSize{1440, 1080};
  transform.crop = auto_aim::core::CropRect{0, 0, 1440, 1080};
  transform.network_size = auto_aim::core::ImageSize{size, size};
  transform.resized_size = auto_aim::core::ImageSize{size, size};
  transform.scale_x = static_cast<double>(size) / 1440.0;
  transform.scale_y = static_cast<double>(size) / 1080.0;

  auto_aim::roi::PreparedNetworkInput input;
  input.bgr_u8_network_image = image;
  input.transform = transform;
  return input;
}

auto_aim::roi::ResolutionConfig make_config(
  const std::vector<auto_aim::roi::ModelVariantAsset> & variants)
{
  auto_aim::roi::ResolutionConfig config;
  config.enabled = true;
  config.variants = variants;
  config.full_search_variant_key = "full640";
  config.minimum_feature_span_network_px = 80.0;
  config.switch_hysteresis_ratio = 0.1;
  config.minimum_hold_time = auto_aim::core::Seconds{0.2};
  config.maximum_quality_age = auto_aim::core::Seconds{0.1};
  return config;
}

}  // namespace

int main()
{
  using namespace auto_aim;
  using namespace auto_aim::roi;

  const std::string root = M09_REPOSITORY_ROOT;

  const auto v5 = asset(
    "full640", root + "/assets/yolov5.xml", "yolov5_anchors_v1", 640,
    "legacy_yolov5_weights", "yolov5_four_keypoints_v1");
  const auto v11 = asset(
    "native640", root + "/assets/yolo11.xml", "yolo11_anchors_v1", 640,
    "legacy_yolo11_weights", "yolo11_four_keypoints_sorted_v1");

  PreparedModelPool pool;
  const auto prepared = pool.prepare({v5, v11});

  check(prepared.size() == 2, "both assets return a preparation record");

  for (const auto & variant : prepared) {
    check(variant.compiled, "variant '" + variant.asset.variant_key + "' is compiled");
    check(variant.warmed_up, "variant '" + variant.asset.variant_key + "' is warmed up");
    check(
      variant.decoder_verified,
      "variant '" + variant.asset.variant_key + "' has a verified decoder mapping");
    check(
      variant.actual_input_shape.size() == 4,
      "variant '" + variant.asset.variant_key + "' exposes a real 4-D input");
    check(
      variant.actual_output_shapes.size() == 1,
      "variant '" + variant.asset.variant_key + "' has exactly one decoded output");
    if (!variant.actual_output_shapes.empty()) {
      const auto & shape = variant.actual_output_shapes[0];
      check(shape.size() == 3 && shape[0] == 1, "the output is a single 3-D batch");
      if (variant.asset.variant_key == "full640") {
        check(shape[1] == 25200 && shape[2] == 22, "yolov5 output is [1,25200,22]");
      } else {
        check(shape[1] == 50 && shape[2] == 8400, "yolo11 output is [1,50,8400]");
      }
    }
  }

  std::printf("1) each variant decodes with its own branch\n");
  const auto key = core::FrameKey{7, 11};
  {
    const auto input = make_input(key, 640);
    const auto decoded_v5 = pool.infer_and_decode("full640", input);
    const auto decoded_v11 = pool.infer_and_decode("native640", input);

    check(decoded_v5.key.stream_epoch == key.stream_epoch, "v5 result keeps its stream epoch");
    check(decoded_v5.key.frame_id == key.frame_id, "v5 result keeps its frame id");
    check(
      decoded_v5.definition.weights_key == v5.semantic_weights_key,
      "v5 result binds the semantic weights key");
    check(
      decoded_v5.definition.keypoint_definition_key ==
        v5.definition.keypoint_definition_key,
      "v5 result binds the keypoint definition key");
    check(
      decoded_v5.detections.size() == 25200,
      "v5 zero input decodes exactly 25200 anchors, got " +
        std::to_string(decoded_v5.detections.size()));

    check(decoded_v11.key.frame_id == key.frame_id, "v11 result keeps its frame id");
    check(
      decoded_v11.definition.weights_key == v11.semantic_weights_key,
      "v11 result binds the semantic weights key");
    check(
      decoded_v11.definition.keypoint_definition_key ==
        v11.definition.keypoint_definition_key,
      "v11 result binds the keypoint definition key");
    check(
      decoded_v11.detections.size() == 8400,
      "v11 zero input decodes exactly 8400 anchors, got " +
        std::to_string(decoded_v11.detections.size()));

    // 重复推理必须稳定：逐帧不 reshape / 不重新编译。
    const auto again = pool.infer_and_decode("native640", input);
    check(again.detections.size() == decoded_v11.detections.size(), "repeat inference is stable");
    check(again.key.frame_id == decoded_v11.key.frame_id, "repeat inference keeps the frame key");
  }

  std::printf("2) unknown or wrongly sized requests do not reshape anything\n");
  {
    const auto input = make_input(key, 640);
    check(pool.infer_and_decode("missing", input).detections.empty(), "unknown variant is refused");

    auto wrong_size = make_input(key, 320);
    check(
      pool.infer_and_decode("full640", wrong_size).detections.empty(),
      "a 320 input is not silently reshaped into a 640 instance");

    auto wrong_transform = input;
    wrong_transform.transform.network_size = core::ImageSize{320, 320};
    check(
      pool.infer_and_decode("full640", wrong_transform).detections.empty(),
      "a transform that disagrees with the model input is refused");

    auto empty_image = input;
    empty_image.bgr_u8_network_image = std::make_shared<cv::Mat>();
    check(
      pool.infer_and_decode("full640", empty_image).detections.empty(),
      "an empty image is refused");
  }

  std::printf("3) missing/incompatible assets keep resolution disabled\n");
  {
    auto config = make_config({v5, v11});
    check(
      !validate_resolution_assets(config, prepared).empty(),
      "real v5 and v11 models decode separately but cannot be switched as equivalent assets");

    auto wrong_ids = v5;
    wrong_ids.physical_point_ids = {3, 2, 1, 0};
    check(!validate_resolution_assets(make_config({wrong_ids}), prepared).empty(),
      "physical ID drift cannot borrow another model's prepared record");
    auto no_variants = config;
    no_variants.variants.clear();
    check(
      !validate_resolution_assets(no_variants, prepared).empty(),
      "enabled resolution without variants is rejected");

    auto no_full = config;
    no_full.full_search_variant_key.clear();
    check(
      !validate_resolution_assets(no_full, prepared).empty(),
      "enabled resolution without a full-search 640 fallback is rejected");

    auto resize_only = v11;
    resize_only.variant_key = "fake320";
    resize_only.input_size = core::ImageSize{320, 320};
    resize_only.output_layout_key = "plain_resize_only";
    auto fake_config = make_config({v5, resize_only});
    auto fake_prepared = prepared;
    auto fake = fake_prepared[1];
    fake.asset = resize_only;
    fake.actual_input_shape = {1, 3, 320, 320};
    fake.actual_output_shapes = {{1, 50, 8400}};
    fake_prepared[1] = fake;
    check(
      !validate_resolution_assets(fake_config, fake_prepared).empty(),
      "a 320 variant that only changes resize and declares no decoder is rejected");

    // 同一个 variant_key 但模型/语义权重/点义/尺寸任一项漂移：不得借用
    // 已准备实例，否则“允许列表”只剩一个名字。
    auto drifted_model = v5;
    drifted_model.model_path = root + "/assets/yolo11.xml";
    auto drifted_model_config = make_config({drifted_model, v11});
    check(
      !validate_resolution_assets(drifted_model_config, prepared).empty(),
      "same key with a different model path is rejected");

    auto drifted_semantic = v5;
    drifted_semantic.semantic_weights_key = "other_semantic_weights";
    auto drifted_semantic_config = make_config({drifted_semantic, v11});
    check(
      !validate_resolution_assets(drifted_semantic_config, prepared).empty(),
      "same key with different semantic weights is rejected");

    auto drifted_point = v5;
    drifted_point.definition.keypoint_definition_key = "other_keypoints";
    auto drifted_point_config = make_config({drifted_point, v11});
    check(
      !validate_resolution_assets(drifted_point_config, prepared).empty(),
      "same key with a different keypoint definition is rejected");

    auto drifted_weights = v5;
    drifted_weights.definition.weights_key = "other_weights";
    auto drifted_weights_config = make_config({drifted_weights, v11});
    check(
      !validate_resolution_assets(drifted_weights_config, prepared).empty(),
      "same key with a different observation weights binding is rejected");

    auto drifted_size = v5;
    drifted_size.input_size = core::ImageSize{320, 320};
    auto drifted_size_config = make_config({drifted_size, v11});
    check(
      !validate_resolution_assets(drifted_size_config, prepared).empty(),
      "same key with a different declared input size is rejected");

    auto drifted_layout = v5;
    drifted_layout.output_layout_key = "yolo11_anchors_v1";
    auto drifted_layout_config = make_config({drifted_layout, v11});
    check(
      !validate_resolution_assets(drifted_layout_config, prepared).empty(),
      "same key with a different decoder contract is rejected");

    auto missing_runtime = config;
    missing_runtime.variants.push_back(asset(
      "unloaded320", root + "/assets/yolov5.xml", "yolov5_anchors_v1", 320,
      "unloaded_weights", "yolov5_four_keypoints_v1"));
    check(
      !validate_resolution_assets(missing_runtime, prepared).empty(),
      "a declared variant without a prepared runtime instance is rejected");

    auto not_warmed = prepared;
    not_warmed[0].warmed_up = false;
    check(
      !validate_resolution_assets(config, not_warmed).empty(),
      "a compiled but non-warmed variant is rejected");

    auto bad_decoder = prepared;
    bad_decoder[0].decoder_verified = false;
    check(
      !validate_resolution_assets(config, bad_decoder).empty(),
      "an unverified decoder mapping is rejected");

    auto no_floor = config;
    no_floor.minimum_feature_span_network_px.reset();
    check(
      !validate_resolution_assets(no_floor, prepared).empty(),
      "enabled resolution without a minimum network span is rejected");

    auto disabled = config;
    disabled.enabled = false;
    disabled.variants.clear();
    disabled.full_search_variant_key.clear();
    disabled.minimum_feature_span_network_px.reset();
    check(
      validate_resolution_assets(disabled, {}).empty(),
      "a disabled resolution block is not validated into an error");
  }

  std::printf("checks=%d failures=%d\n", g_checks, g_failures);
  return g_failures == 0 ? 0 : 1;
}
