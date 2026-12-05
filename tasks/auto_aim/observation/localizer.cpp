// M09：可选局部关键点定位。
//
// 只做“全局发现之后的原图局部细化”：真实模型、真实张量映射、真实预热、
// 独立推理预算、保留 observation_id。缺任何一项都保持原检测证据并明确拒绝，
// 不以预测点补缺，也不与 legacy_lightbar 隐式叠加。
#include "localizer.hpp"

#include <algorithm>
#include <cmath>
#include <cctype>
#include <cstdlib>
#include <filesystem>
#include <memory>
#include <openvino/openvino.hpp>
#include <opencv2/opencv.hpp>
#include <string>
#include <utility>
#include <vector>

namespace auto_aim::observation
{
namespace
{
using Clock = std::chrono::steady_clock;

bool finite(double v) { return std::isfinite(v); }

std::string lower_copy(std::string value)
{
  std::transform(value.begin(), value.end(), value.begin(), [](unsigned char c) {
    return static_cast<char>(std::tolower(c));
  });
  return value;
}

// 只接受两种已明确坐标语义的输出布局。未知布局不猜。
enum class KeypointLayout { unknown, normalized, network_absolute };

KeypointLayout keypoint_layout(const std::string & key)
{
  const std::string lower = lower_copy(key);
  if (lower.find("normalized") != std::string::npos) return KeypointLayout::normalized;
  if (lower.find("absolute") != std::string::npos) return KeypointLayout::network_absolute;
  return KeypointLayout::unknown;
}

std::vector<std::int64_t> concrete_shape(const ov::PartialShape & shape)
{
  if (!shape.is_static()) return {};
  const ov::Shape concrete = shape.to_shape();
  return std::vector<std::int64_t>(concrete.begin(), concrete.end());
}

bool input_shape_compatible(
  const core::ImageSize & declared, const std::vector<std::int64_t> & shape)
{
  if (shape.size() != 4 || shape[0] != 1 || declared.width <= 0 || declared.height <= 0) {
    return false;
  }
  if (shape[1] == 3) {
    return shape[2] == declared.height && shape[3] == declared.width;
  }
  if (shape[3] == 3) {
    return shape[1] == declared.height && shape[2] == declared.width;
  }
  return false;
}

// 输出必须是“每个检测 4 个关键点”的一个张量：8 个值（可选第 9 个置信度）。
std::size_t keypoint_values(const std::vector<std::int64_t> & shape)
{
  if (shape.empty()) return 0;
  if (shape.size() == 2 && shape[0] == 1) {
    return static_cast<std::size_t>(std::max<std::int64_t>(0, shape[1]));
  }
  if (shape.size() == 3 && shape[0] == 1 && shape[1] == 1) {
    return static_cast<std::size_t>(std::max<std::int64_t>(0, shape[2]));
  }
  if (shape.size() == 3 && shape[0] == 1 && shape[2] == 1) {
    return static_cast<std::size_t>(std::max<std::int64_t>(0, shape[1]));
  }
  return 0;
}

bool mapping_compatible(const std::vector<std::int64_t> & shape)
{
  const std::size_t values = keypoint_values(shape);
  return values == 8 || values == 9;
}

double polygon_area(const std::array<core::PixelPoint, 4> & points)
{
  double twice = 0;
  for (std::size_t i = 0; i < 4; ++i) {
    const std::size_t j = (i + 1) % 4;
    twice += points[i].x * points[j].y - points[j].x * points[i].y;
  }
  return std::abs(twice) * 0.5;
}

bool name_consistent(const core::ObservationDefinition & definition)
{
  return !definition.weights_key.empty() && !definition.keypoint_definition_key.empty();
}

}  // namespace

struct PreparedKeypointLocalizer::State
{
  struct LocalizerAsset asset;
  ov::Core core;
  std::optional<ov::CompiledModel> compiled;
  LocalizerPreparation preparation;
  bool ready = false;
  std::string device = "CPU";

  State()
  {
    if (const char * env = std::getenv("SP_VISION_OPENVINO_DEVICE")) {
      if (env[0] != '\0') device = env;
    }
  }
};

PreparedKeypointLocalizer::PreparedKeypointLocalizer() : state_(std::make_unique<State>()) {}

PreparedKeypointLocalizer::~PreparedKeypointLocalizer() = default;

LocalizerPreparation PreparedKeypointLocalizer::prepare(const LocalizerAsset & asset)
{
  state_->asset = asset;
  state_->compiled.reset();
  state_->ready = false;
  state_->preparation = LocalizerPreparation{};

  auto fail = [this]() {
    state_->preparation.compiled = false;
    state_->preparation.warmed_up = false;
    state_->preparation.keypoint_mapping_verified = false;
    state_->ready = false;
    return state_->preparation;
  };

  if (asset.model_path.empty() || !std::filesystem::exists(asset.model_path)) return fail();
  if (
    asset.input_size.width <= 0 || asset.input_size.height <= 0 ||
    !name_consistent(asset.definition)) {
    return fail();
  }
  if (keypoint_layout(asset.output_layout_key) == KeypointLayout::unknown) return fail();

  try {
    auto model = state_->core.read_model(asset.model_path);
    const auto inputs = model->inputs();
    const auto outputs = model->outputs();
    if (inputs.size() != 1 || outputs.size() != 1) return fail();

    const auto input_shape = concrete_shape(inputs[0].get_partial_shape());
    if (!input_shape_compatible(asset.input_size, input_shape)) return fail();

    ov::preprocess::PrePostProcessor ppp(model);
    auto & input = ppp.input();
    const bool nchw = input_shape.size() == 4 && input_shape[1] == 3;
    input.tensor()
      .set_element_type(ov::element::u8)
      .set_shape(
        {1, asset.input_size.height, asset.input_size.width, 3})
      .set_layout("NHWC")
      .set_color_format(ov::preprocess::ColorFormat::BGR);
    input.model().set_layout(nchw ? "NCHW" : "NHWC");
    input.preprocess()
      .convert_element_type(ov::element::f32)
      .convert_color(ov::preprocess::ColorFormat::RGB)
      .scale(255.0);

    model = ppp.build();
    auto compiled = state_->core.compile_model(
      model, state_->device,
      ov::hint::performance_mode(ov::hint::PerformanceMode::LATENCY));

    const auto compiled_input = concrete_shape(compiled.input().get_partial_shape());
    if (!input_shape_compatible(asset.input_size, compiled_input)) return fail();

    const auto output_ports = compiled.outputs();
    if (output_ports.size() != 1) return fail();
    const auto output_shape = concrete_shape(output_ports[0].get_partial_shape());
    if (!mapping_compatible(output_shape)) return fail();

    state_->preparation.input_shape = compiled_input;
    state_->preparation.output_shapes.push_back(output_shape);
    state_->preparation.compiled = true;
    state_->preparation.keypoint_mapping_verified = true;

    // 预热：真实零输入推理。形状与有限性检查不等于定位精度。
    cv::Mat zero(asset.input_size.height, asset.input_size.width, CV_8UC3, cv::Scalar(0, 0, 0));
    ov::Tensor warmup_input(
      ov::element::u8,
      {1, static_cast<std::size_t>(asset.input_size.height),
       static_cast<std::size_t>(asset.input_size.width), 3},
      zero.data);
    auto request = compiled.create_infer_request();
    request.set_input_tensor(warmup_input);
    request.infer();

    const auto output = request.get_output_tensor();
    const auto actual_output_shape = output.get_shape();
    if (
      std::vector<std::int64_t>(actual_output_shape.begin(), actual_output_shape.end()) !=
      output_shape) {
      return fail();
    }
    if (output.get_element_type() == ov::element::f32 && output.get_size() > 0) {
      const float * values = output.data<const float>();
      for (std::size_t i = 0; i < output.get_size(); ++i) {
        if (!std::isfinite(values[i])) return fail();
      }
    }
    state_->preparation.warmed_up = true;
    state_->ready = true;
    state_->compiled = compiled;
    return state_->preparation;
  } catch (const std::exception &) {
    return fail();
  }
}

LocalizationResult PreparedKeypointLocalizer::refine(
  const cv::Mat & original_image, const ImageDetections & candidates, unsigned int inference_budget)
{
  LocalizationResult result;
  result.detections = candidates;

  const auto reject_all = [&result](Rejection reason) {
    for (const auto & detection : result.detections.detections) {
      result.rejected.push_back({detection.id, reason});
    }
  };

  if (original_image.empty()) {
    reject_all(Rejection::invalid_geometry);
    return result;
  }
  if (!state_->ready || !state_->compiled.has_value()) {
    // 未启用/未准备好：保留原证据，明确拒绝，不伪造定位成功。
    reject_all(Rejection::unsupported_refinement);
    return result;
  }
  if (inference_budget == 0) {
    reject_all(Rejection::unsupported_refinement);
    return result;
  }

  const auto layout = keypoint_layout(state_->asset.output_layout_key);
  if (layout == KeypointLayout::unknown) {
    reject_all(Rejection::unsupported_refinement);
    return result;
  }

  // 预算不足时整批拒绝，保留全原证据：不允许“一半局部、一半检测”的混合批次，
  // 更不能悄悄丢掉没跑完的候选。
  if (candidates.detections.size() > inference_budget) {
    reject_all(Rejection::unsupported_refinement);
    return result;
  }

  // 全部成功才替换；任一候选失败则整批保留原证据，避免点义/坐标来源混合。
  std::vector<ImageDetection> refined_detections;
  refined_detections.reserve(candidates.detections.size());

  for (std::size_t index = 0; index < result.detections.detections.size(); ++index) {
    const ImageDetection & source = result.detections.detections[index];
    ImageDetection refined = source;

    const auto & box = source.geometry.box;
    if (!finite(box.x) || !finite(box.y) || !finite(box.width) || !finite(box.height) ||
        box.width <= 0 || box.height <= 0) {
      result.rejected.push_back({source.id, Rejection::invalid_geometry});
      continue;
    }

    // 局部搜索窗口：在检测框基础上各方向扩一部分。必须真实裁到原图内。
    const double margin_x = std::max(4.0, box.width * 0.25);
    const double margin_y = std::max(4.0, box.height * 0.25);
    const int x0 = std::max(0, static_cast<int>(std::floor(box.x - margin_x)));
    const int y0 = std::max(0, static_cast<int>(std::floor(box.y - margin_y)));
    const int x1 = std::min(
      original_image.cols, static_cast<int>(std::ceil(box.x + box.width + margin_x)));
    const int y1 = std::min(
      original_image.rows, static_cast<int>(std::ceil(box.y + box.height + margin_y)));

    if (x1 <= x0 || y1 <= y0) {
      result.rejected.push_back({source.id, Rejection::invalid_geometry});
      continue;
    }

    const cv::Mat crop = original_image(cv::Rect(x0, y0, x1 - x0, y1 - y0));

    const int network_w = state_->asset.input_size.width;
    const int network_h = state_->asset.input_size.height;
    const double scale = std::min(
      static_cast<double>(network_w) / crop.cols,
      static_cast<double>(network_h) / crop.rows);
    const int resized_w = std::max(1, static_cast<int>(crop.cols * scale));
    const int resized_h = std::max(1, static_cast<int>(crop.rows * scale));
    if (resized_w > network_w || resized_h > network_h) {
      result.rejected.push_back({source.id, Rejection::invalid_geometry});
      continue;
    }

    cv::Mat canvas(network_h, network_w, CV_8UC3, cv::Scalar(0, 0, 0));
    cv::resize(crop, canvas(cv::Rect(0, 0, resized_w, resized_h)), {resized_w, resized_h});

    try {
      ov::Tensor input_tensor(
        ov::element::u8,
        {1, static_cast<std::size_t>(network_h), static_cast<std::size_t>(network_w), 3},
        canvas.data);
      auto request = state_->compiled->create_infer_request();
      request.set_input_tensor(input_tensor);
      request.infer();
      ++result.inference_count;

      const auto output = request.get_output_tensor();
      const auto shape = output.get_shape();
      const std::size_t value_count = keypoint_values(
        std::vector<std::int64_t>(shape.begin(), shape.end()));
      if (value_count < 8 || output.get_element_type() != ov::element::f32) {
        result.rejected.push_back({source.id, Rejection::update_failed});
        continue;
      }

      const float * data = output.data<const float>();
      std::array<core::PixelPoint, 4> original_corners{};
      bool ok = true;
      for (std::size_t i = 0; i < 4 && ok; ++i) {
        double x = static_cast<double>(data[i * 2 + 0]);
        double y = static_cast<double>(data[i * 2 + 1]);
        if (!finite(x) || !finite(y)) {
          ok = false;
          break;
        }

        if (layout == KeypointLayout::normalized) {
          if (x < 0.0 || x > 1.0 || y < 0.0 || y > 1.0) {
            ok = false;
            break;
          }
          x *= network_w;
          y *= network_h;
        } else {
          if (x < 0.0 || x > network_w || y < 0.0 || y > network_h) {
            ok = false;
            break;
          }
        }

        // 补边区里的输出不是原图内容响应，拒绝而不是夹紧。
        if (x < 0.0 || x >= resized_w || y < 0.0 || y >= resized_h) {
          ok = false;
          break;
        }

        // Integer resize dimensions give different realized scales per axis.
        original_corners[i].x = static_cast<double>(x0) + x * crop.cols / resized_w;
        original_corners[i].y = static_cast<double>(y0) + y * crop.rows / resized_h;

        if (
          original_corners[i].x < 0 || original_corners[i].x >= original_image.cols ||
          original_corners[i].y < 0 || original_corners[i].y >= original_image.rows) {
          ok = false;
        }
      }

      if (!ok || polygon_area(original_corners) <= 1e-3) {
        result.rejected.push_back({source.id, Rejection::invalid_geometry});
        continue;
      }

      refined.detector_corners_original = refined.geometry.corners;
      refined.geometry.corners = original_corners;

      double min_x = original_corners[0].x, max_x = original_corners[0].x;
      double min_y = original_corners[0].y, max_y = original_corners[0].y;
      for (const auto & corner : original_corners) {
        min_x = std::min(min_x, corner.x);
        max_x = std::max(max_x, corner.x);
        min_y = std::min(min_y, corner.y);
        max_y = std::max(max_y, corner.y);
      }
      refined.geometry.box = core::PixelBox{min_x, min_y, max_x - min_x, max_y - min_y};
      refined.geometry.center = core::PixelPoint{(min_x + max_x) * 0.5, (min_y + max_y) * 0.5};
      refined.center_normalized = core::PixelPoint{
        refined.geometry.center.x / original_image.cols,
        refined.geometry.center.y / original_image.rows};

      // Solver 的契约是显式 physical_points 优先于 corners。若有显式点，必须用
      // 同一组精修像点替换，否则 PnP 仍按旧定位求解。只接受 0..3 这四个合法 ID；
      // 非法对应关系整条拒绝，不留下“角点已精修、像点仍是旧值”的混用状态。
      if (!refined.physical_points.empty()) {
        std::array<bool, 4> seen{};
        bool explicit_ok = refined.physical_points.size() == 4;
        for (const auto & point : refined.physical_points) {
          if (!point.valid || point.id >= seen.size() || seen[point.id]) {
            explicit_ok = false;
            break;
          }
          seen[point.id] = true;
        }
        for (bool valid : seen) explicit_ok = explicit_ok && valid;
        if (!explicit_ok) {
          result.rejected.push_back({source.id, Rejection::unknown_point_correspondence});
          continue;
        }
        for (auto & point : refined.physical_points) {
          point.position = original_corners[point.id];
          // 原检测器的逐点协方差属于旧像点，不能冒充精修误差。
          point.calibrated_covariance.reset();
        }
      }
      // 精修角点的误差来源是局部模型，不是原检测器；旧标定键/协方差必须清空，
      // 不能用检测器的标定资产为精修结果背书。
      refined.quality = KeypointQuality{};

      // 逐观测保存实际输入变换：局部窗口、实际整数缩放与补边。
      // 质量记录必须用它绑定校准资产，不能继续沿用主检测器（可能是 640×640）的变换。
      core::FrameTransform input_transform;
      input_transform.key = candidates.key;
      input_transform.original_size = core::ImageSize{original_image.cols, original_image.rows};
      input_transform.crop = core::CropRect{x0, y0, x1 - x0, y1 - y0};
      input_transform.network_size = core::ImageSize{network_w, network_h};
      input_transform.resized_size = core::ImageSize{resized_w, resized_h};
      input_transform.scale_x = static_cast<double>(resized_w) / crop.cols;
      input_transform.scale_y = static_cast<double>(resized_h) / crop.rows;
      input_transform.pad_left = 0;
      input_transform.pad_top = 0;
      input_transform.pad_right = network_w - resized_w;
      input_transform.pad_bottom = network_h - resized_h;
      refined.input_transform = input_transform;

      // 保留 observation_id 与原图坐标；不新增未来点，不替换分类证据。
      refined.id = source.id;
      refined_detections.push_back(refined);
    } catch (const std::exception &) {
      result.rejected.push_back({source.id, Rejection::update_failed});
    }
  }

  if (refined_detections.size() != candidates.detections.size()) {
    // 任一候选失败：整批回滚、整批记拒绝，不留下“部分已局部化”的混合批次。
    std::vector<RejectedObservation> rejections;
    const Rejection reason =
      result.rejected.empty() ? Rejection::update_failed : result.rejected.front().reason;
    for (const auto & detection : candidates.detections) {
      rejections.push_back({detection.id, reason});
    }
    result.detections = candidates;
    result.rejected = std::move(rejections);
    return result;
  }

  // 已经全部来自同一局部模型：批次点义/权重切换为本模型的自身定义，
  // 下游几何解析必须重新核对该定义，不能继续沿用检测器的旧定义。
  result.detections.definition = state_->asset.definition;
  result.detections.detections = std::move(refined_detections);
  return result;
}

std::vector<std::string> validate_localizer_assets(
  const LocalizationConfig & config, const LocalizerPreparation & prepared,
  CornerRefinementPolicy refinement)
{
  std::vector<std::string> issues;

  if (!config.enabled) return issues;

  if (!config.asset.has_value()) {
    issues.push_back("localizer is enabled but no asset is declared");
    return issues;
  }
  const LocalizerAsset & asset = *config.asset;

  // 与旧灯条修正不可隐式叠加：两种角点来源只能显式选一个。
  if (refinement == CornerRefinementPolicy::legacy_lightbar) {
    issues.push_back(
      "localizer cannot be stacked with legacy_lightbar; choose exactly one corner source");
  }

  if (asset.model_path.empty()) {
    issues.push_back("localizer asset has no model path");
  }
  if (asset.input_size.width <= 0 || asset.input_size.height <= 0) {
    issues.push_back("localizer asset has a non-positive input size");
  }
  if (
    asset.definition.weights_key.empty() ||
    asset.definition.keypoint_definition_key.empty()) {
    issues.push_back("localizer asset has no observation definition binding");
  }
  if (keypoint_layout(asset.output_layout_key) == KeypointLayout::unknown) {
    issues.push_back(
      "localizer output layout must explicitly declare normalized or network_absolute coordinates");
  }

  if (!prepared.compiled) issues.push_back("localizer model is not compiled");
  if (!prepared.warmed_up) issues.push_back("localizer model has no successful warm-up");
  if (!prepared.keypoint_mapping_verified) {
    issues.push_back("localizer keypoint tensor mapping is not verified");
  }
  if (!input_shape_compatible(asset.input_size, prepared.input_shape)) {
    issues.push_back("localizer actual input tensor does not match the declared input size");
  }

  std::size_t compatible_outputs = 0;
  for (const auto & shape : prepared.output_shapes) {
    if (mapping_compatible(shape)) ++compatible_outputs;
  }
  if (prepared.output_shapes.empty()) {
    issues.push_back("localizer has no output tensor shape");
  } else if (compatible_outputs != 1) {
    issues.push_back(
      "localizer needs exactly one 8/9-value keypoint output tensor");
  }

  if (!config.maximum_inferences_per_frame.has_value()) {
    issues.push_back("localizer requires an explicit per-frame inference budget");
  } else if (*config.maximum_inferences_per_frame == 0) {
    issues.push_back("localizer per-frame inference budget must be non-zero");
  }

  return issues;
}

}  // namespace auto_aim::observation
