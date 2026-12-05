// M09：预热模型池、联合 ROI/输入档位选择。
//
// 资产门控是硬约束：没有真实模型、真实张量形状、真实解码映射和预热，
// 本模块不启用任何非 640 档位，也不把“只改 resize”伪装成 320 支持。
#include "resolution.hpp"

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cstdlib>
#include <cmath>
#include <filesystem>
#include <limits>
#include <map>
#include <memory>
#include <opencv2/opencv.hpp>
#include <openvino/openvino.hpp>
#include <string>
#include <vector>

#include "tasks/auto_aim/core/estimate.hpp"
#include "tasks/auto_aim/solver.hpp"

namespace auto_aim::roi
{
namespace
{
using Clock = std::chrono::steady_clock;

enum class DecoderKind { unknown, yolov5, yolo11 };

std::string lower_copy(std::string value)
{
  std::transform(value.begin(), value.end(), value.begin(), [](unsigned char c) {
    return static_cast<char>(std::tolower(c));
  });
  return value;
}

// 档位资产必须显式声明输出解释；不能仅凭输出张量形状猜分支。
DecoderKind decoder_kind(const std::string & output_layout_key)
{
  const std::string key = lower_copy(output_layout_key);
  if (key.find("yolov5") != std::string::npos || key.find("v5") != std::string::npos) {
    return DecoderKind::yolov5;
  }
  if (key.find("yolo11") != std::string::npos || key.find("v11") != std::string::npos) {
    return DecoderKind::yolo11;
  }
  return DecoderKind::unknown;
}

const char * decoder_name(DecoderKind kind)
{
  switch (kind) {
    case DecoderKind::yolov5: return "yolov5";
    case DecoderKind::yolo11: return "yolo11";
    case DecoderKind::unknown: return "unknown";
  }
  return "unknown";
}

bool finite(double v) { return std::isfinite(v); }

bool compatible_input_shape(
  const ImageSize & declared, const std::vector<std::int64_t> & actual)
{
  if (actual.size() != 4 || actual[0] != 1 || declared.width <= 0 || declared.height <= 0) {
    return false;
  }
  // 允许 IR 以 NCHW 或 NHWC 表达；预处理会在两者之间显式转换。
  if (actual[1] == 3) {
    return actual[2] == declared.height && actual[3] == declared.width;
  }
  if (actual[3] == 3) {
    return actual[1] == declared.height && actual[2] == declared.width;
  }
  return false;
}

bool decoder_matches_shape(DecoderKind kind, const std::vector<std::int64_t> & shape)
{
  if (shape.size() != 3 || shape[0] != 1) return false;
  if (kind == DecoderKind::yolov5) {
    // v5 真实输出 [1,25200,22]，行是 anchor。
    return shape[1] > 0 && shape[2] == 22;
  }
  if (kind == DecoderKind::yolo11) {
    // v11 真实输出 [1,50,8400]：4 + 38 类 + 8 关键点。
    return shape[1] == 50 && shape[2] > 0;
  }
  return false;
}

std::vector<std::int64_t> static_shape(const ov::PartialShape & shape)
{
  if (!shape.is_static()) return {};
  const ov::Shape concrete = shape.to_shape();
  return std::vector<std::int64_t>(concrete.begin(), concrete.end());
}

std::string device_from_environment()
{
  if (const char * device = std::getenv("SP_VISION_OPENVINO_DEVICE")) {
    if (device[0] != '\0') return device;
  }
  return "CPU";
}

bool decode_branch(
  DecoderKind kind, const cv::Mat & output, const FrameKey & key, NetworkDetections & decoded)
{
  if (kind == DecoderKind::yolov5) {
    decoded = decode_yolov5_output(output, key);
    return true;
  }
  if (kind == DecoderKind::yolo11) {
    decoded = decode_yolo11_output(output, key);
    return true;
  }
  return false;
}

}  // namespace

// ---------------------------------------------------------------------------
// PreparedModelPool
// ---------------------------------------------------------------------------
struct PreparedModelPool::State
{
  struct Entry
  {
    PreparedVariant variant;
    std::optional<ov::CompiledModel> compiled;
  };

  ov::Core core;
  std::map<std::string, Entry> entries;
  std::string device = device_from_environment();
};

PreparedModelPool::PreparedModelPool() : state_(std::make_unique<State>()) {}

PreparedModelPool::~PreparedModelPool() = default;

std::vector<PreparedVariant> PreparedModelPool::prepare(
  const std::vector<ModelVariantAsset> & assets)
{
  state_->entries.clear();

  std::vector<PreparedVariant> prepared;
  prepared.reserve(assets.size());

  for (const auto & asset : assets) {
    PreparedVariant variant;
    variant.asset = asset;

    const auto started = Clock::now();

    try {
      if (asset.model_path.empty() || !std::filesystem::exists(asset.model_path)) {
        prepared.push_back(std::move(variant));
        continue;
      }
      if (!(asset.input_size.width > 0) || !(asset.input_size.height > 0)) {
        prepared.push_back(std::move(variant));
        continue;
      }

      auto model = state_->core.read_model(asset.model_path);

      // 只接受静态、单输入、NCHW 或 NHWC 且末维/通道为 3 的检测模型。
      const auto model_inputs = model->inputs();
      const auto model_outputs = model->outputs();
      if (model_inputs.size() != 1 || model_outputs.size() != 1) {
        prepared.push_back(std::move(variant));
        continue;
      }

      const std::vector<std::int64_t> declared_input =
        static_shape(model_inputs[0].get_partial_shape());
      if (!compatible_input_shape(asset.input_size, declared_input)) {
        prepared.push_back(std::move(variant));
        continue;
      }

      ov::preprocess::PrePostProcessor ppp(model);
      auto & input = ppp.input();
      const bool nchw = declared_input.size() == 4 && declared_input[1] == 3;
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

      const auto compiled_input = static_shape(compiled.input().get_partial_shape());
      if (!compatible_input_shape(asset.input_size, compiled_input)) {
        prepared.push_back(std::move(variant));
        continue;
      }

      const auto output_ports = compiled.outputs();
      if (output_ports.size() != 1) {
        prepared.push_back(std::move(variant));
        continue;
      }
      const std::vector<std::int64_t> actual_output =
        static_shape(output_ports[0].get_partial_shape());
      if (actual_output.empty()) {
        prepared.push_back(std::move(variant));
        continue;
      }

      variant.actual_input_shape = compiled_input;
      variant.actual_output_shapes.push_back(actual_output);
      variant.compiled = true;
      variant.decoder_verified = decoder_matches_shape(
        decoder_kind(asset.output_layout_key), actual_output);

      state_->entries[asset.variant_key] = State::Entry{variant, compiled};

      // 预热只验证“当前实例能跑通、输出有限”，不证明检测精度。
      const auto warmup_started = Clock::now();
      try {
        cv::Mat zero(
          asset.input_size.height, asset.input_size.width, CV_8UC3, cv::Scalar(0, 0, 0));
        ov::Tensor input_tensor(
          ov::element::u8,
          {1, static_cast<std::size_t>(asset.input_size.height),
           static_cast<std::size_t>(asset.input_size.width), 3},
          zero.data);
        auto request = compiled.create_infer_request();
        request.set_input_tensor(input_tensor);
        request.infer();

        const auto output_tensor = request.get_output_tensor();
        const auto output_shape = output_tensor.get_shape();
        bool finite_output = output_tensor.get_size() > 0;
        if (finite_output && output_tensor.get_element_type() == ov::element::f32) {
          const float * values = output_tensor.data<const float>();
          for (std::size_t i = 0; i < std::min<std::size_t>(output_tensor.get_size(), 16); ++i) {
            if (!std::isfinite(values[i])) {
              finite_output = false;
              break;
            }
          }
        }
        if (finite_output && output_shape.size() == 3) {
          variant.warmed_up = true;
        }
      } catch (const std::exception &) {
        variant.warmed_up = false;
      }

      variant.compilation_time = std::chrono::duration<double>(warmup_started - started);
      variant.warmup_time = std::chrono::duration<double>(Clock::now() - warmup_started);

      state_->entries[asset.variant_key].variant = variant;
      state_->entries[asset.variant_key].compiled = compiled;
      prepared.push_back(std::move(variant));
    } catch (const std::exception &) {
      // 一个资产加载失败不能污染其他档位，也不能伪造 compiled=true。
      variant.compiled = false;
      variant.warmed_up = false;
      variant.decoder_verified = false;
      prepared.push_back(std::move(variant));
    }
  }

  return prepared;
}

NetworkDetections PreparedModelPool::infer_and_decode(
  const std::string & variant_key, const PreparedNetworkInput & input)
{
  NetworkDetections empty;
  empty.key = input.transform.key;

  const auto it = state_->entries.find(variant_key);
  if (it == state_->entries.end()) return empty;
  State::Entry & entry = it->second;
  if (
    !entry.variant.compiled || !entry.variant.warmed_up ||
    !entry.variant.decoder_verified || !entry.compiled.has_value()) {
    return empty;
  }

  const auto & asset = entry.variant.asset;
  const auto & image = *input.bgr_u8_network_image;
  if (image.empty()) return empty;
  if (
    image.cols != asset.input_size.width || image.rows != asset.input_size.height ||
    image.type() != CV_8UC3) {
    return empty;
  }
  if (
    input.transform.network_size.width != asset.input_size.width ||
    input.transform.network_size.height != asset.input_size.height) {
    return empty;
  }

  try {
    // 逐帧只使用已编译实例：不 reshape、不 compile、不改输入尺寸。
    const cv::Mat contiguous = image.isContinuous() ? image : image.clone();
    ov::Tensor input_tensor(
      ov::element::u8,
      {1, static_cast<std::size_t>(image.rows), static_cast<std::size_t>(image.cols), 3},
      const_cast<unsigned char *>(contiguous.data));

    auto request = entry.compiled->create_infer_request();
    request.set_input_tensor(input_tensor);
    request.infer();

    const auto output_tensor = request.get_output_tensor();
    const auto output_shape = output_tensor.get_shape();
    if (output_shape.size() != 3 || output_shape[0] != 1) return empty;
    if (output_tensor.get_element_type() != ov::element::f32) return empty;

    const int rows = static_cast<int>(output_shape[1]);
    const int cols = static_cast<int>(output_shape[2]);
    if (rows <= 0 || cols <= 0) return empty;
    cv::Mat output(rows, cols, CV_32F, output_tensor.data());

    const DecoderKind kind = decoder_kind(asset.output_layout_key);
    NetworkDetections decoded;
    if (!decode_branch(kind, output, input.transform.key, decoded)) return empty;

    decoded.key = input.transform.key;
    decoded.definition = asset.definition;
    decoded.definition.weights_key = asset.semantic_weights_key;
    return decoded;
  } catch (const std::exception &) {
    return empty;
  }
}

// ---------------------------------------------------------------------------
// 联合 ROI / 输入档位
// ---------------------------------------------------------------------------
ProjectedFeatureScale estimate_projected_feature_scale(
  const core::EstimateSnapshot & estimate, const Solver & solver, const FrameContext & frame)
{
  ProjectedFeatureScale result;
  result.key = frame.key;
  result.target_generation = estimate.target_generation;
  result.keypoint_definition_key =
    estimate.model.geometry.compatible_observation.keypoint_definition_key;

  if (core::validate_estimate(estimate) != core::EstimateFailure::none) return result;
  if (estimate.state_time > frame.timing.image_time) return result;
  if (estimate.state_time == core::TimePoint{}) return result;

  const auto predicted = core::propagate_estimate(estimate, frame.timing.image_time);
  if (!predicted.estimate.has_value() || predicted.reason != core::EstimateFailure::none) {
    return result;
  }
  const auto & at_frame = *predicted.estimate;

  const auto armors = core::enumerate_model_armors(at_frame);
  if (armors.empty()) return result;

  double minimum_span = std::numeric_limits<double>::max();
  bool any = false;
  for (const auto & armor : armors) {
    const auto projected = solver.reproject_armor_checked(
      armor, at_frame.model.geometry, frame, 1e-6);
    if (!projected.has_value() || projected->support_points.empty()) continue;

    double min_x = std::numeric_limits<double>::max();
    double min_y = std::numeric_limits<double>::max();
    double max_x = std::numeric_limits<double>::lowest();
    double max_y = std::numeric_limits<double>::lowest();
    bool finite_points = true;
    for (const auto & point : projected->support_points) {
      if (!finite(point.x) || !finite(point.y)) {
        finite_points = false;
        break;
      }
      min_x = std::min(min_x, point.x);
      min_y = std::min(min_y, point.y);
      max_x = std::max(max_x, point.x);
      max_y = std::max(max_y, point.y);
    }
    if (!finite_points) continue;

    // 固定支撑区域的短边是“本帧预测特征跨度”的保守代理；
    // 不使用本帧检测结果，避免因果循环。
    const double span = std::min(max_x - min_x, max_y - min_y);
    if (finite(span) && span > 0) {
      minimum_span = std::min(minimum_span, span);
      any = true;
    }
  }

  if (any) result.minimum_span_original_px = minimum_span;
  return result;
}

std::vector<ConfigIssue> validate_resolution_assets(
  const ResolutionConfig & config, const std::vector<PreparedVariant> & prepared)
{
  std::vector<ConfigIssue> issues;
  if (!config.enabled) return issues;

  if (config.variants.empty()) {
    issues.push_back(
      {"predictive_roi.resolution.variants",
       "resolution is enabled but no model variant asset is declared"});
    return issues;
  }
  if (config.full_search_variant_key.empty()) {
    issues.push_back(
      {"predictive_roi.resolution.full_search_variant_key",
       "resolution is enabled but no compatible full-search 640 variant is declared"});
  }
  if (!config.minimum_feature_span_network_px.has_value()) {
    issues.push_back(
      {"predictive_roi.resolution.minimum_feature_span_network_px",
       "resolution is enabled but no minimum network feature span is configured"});
  } else if (
    !finite(*config.minimum_feature_span_network_px) ||
    *config.minimum_feature_span_network_px <= 0) {
    issues.push_back(
      {"predictive_roi.resolution.minimum_feature_span_network_px",
       "minimum network feature span must be finite and positive"});
  }
  if (config.switch_hysteresis_ratio.has_value()) {
    if (
      !finite(*config.switch_hysteresis_ratio) || *config.switch_hysteresis_ratio < 0) {
      issues.push_back(
        {"predictive_roi.resolution.switch_hysteresis_ratio",
         "switch hysteresis ratio must be finite and non-negative"});
    }
  }
  if (config.minimum_hold_time.has_value() &&
      (!finite(config.minimum_hold_time->count()) || config.minimum_hold_time->count() < 0)) {
    issues.push_back(
      {"predictive_roi.resolution.minimum_hold_time",
       "minimum hold time must be finite and non-negative"});
  }
  if (config.maximum_quality_age.has_value() &&
      (!finite(config.maximum_quality_age->count()) || config.maximum_quality_age->count() <= 0)) {
    issues.push_back(
      {"predictive_roi.resolution.maximum_quality_age",
       "maximum quality age must be finite and positive"});
  }

  // All switchable variants share the same semantic and fixed four-point decoder
  // contract. Equal output dimensions alone do not establish compatibility.
  if (!config.variants.empty()) {
    const auto & reference = config.variants.front();
    for (const auto & asset : config.variants) {
      if (asset.semantic_weights_key != reference.semantic_weights_key ||
          asset.definition.weights_key != reference.definition.weights_key ||
          asset.definition.keypoint_definition_key != reference.definition.keypoint_definition_key ||
          asset.output_layout_key != reference.output_layout_key ||
          asset.semantic_weights_key != asset.definition.weights_key) {
        issues.push_back({"predictive_roi.resolution.variants", "incompatible weights/keypoint IDs/decoder contract across variants"});
      }
    }
  }
  std::map<std::string, bool> declared;
  bool has_full_640 = false;
  for (const auto & asset : config.variants) {
    if (asset.variant_key.empty()) {
      issues.push_back({"predictive_roi.resolution.variants", "variant key is empty"});
      continue;
    }
    if (!declared.emplace(asset.variant_key, true).second) {
      issues.push_back(
        {"predictive_roi.resolution.variants",
         "duplicate variant key '" + asset.variant_key + "'"});
    }
    if (asset.model_path.empty()) {
      issues.push_back(
        {"predictive_roi.resolution.variants",
         "variant '" + asset.variant_key + "' has no model path"});
    }
    if (asset.semantic_weights_key.empty() || asset.output_layout_key.empty()) {
      issues.push_back(
        {"predictive_roi.resolution.variants",
         "variant '" + asset.variant_key +
           "' must declare semantic weights and output layout keys"});
    }
    if (
      asset.definition.weights_key.empty() ||
      asset.definition.keypoint_definition_key.empty()) {
      issues.push_back(
        {"predictive_roi.resolution.variants",
         "variant '" + asset.variant_key + "' has no observation definition binding"});
    }
    if (asset.input_size.width <= 0 || asset.input_size.height <= 0) {
      issues.push_back(
        {"predictive_roi.resolution.variants",
         "variant '" + asset.variant_key + "' has a non-positive input size"});
    }

    if (asset.physical_point_ids != std::array<core::GeometryPointId, 4>{0, 1, 2, 3})
      issues.push_back({"predictive_roi.resolution.variants", "unsupported physical point IDs for the fixed four-point decoder"});
    const auto kind = decoder_kind(asset.output_layout_key);
    if (kind == DecoderKind::unknown) {
      issues.push_back(
        {"predictive_roi.resolution.output_layout_key",
         "variant '" + asset.variant_key +
           "' does not bind a known v5/v11 decoder; a resize-only 320 clone is not accepted"});
    }

    const auto same_declared_asset =
      [](const ModelVariantAsset & declared, const ModelVariantAsset & actual) {
        return declared.variant_key == actual.variant_key &&
               declared.model_path == actual.model_path &&
               declared.semantic_weights_key == actual.semantic_weights_key &&
               declared.output_layout_key == actual.output_layout_key &&
           declared.physical_point_ids == actual.physical_point_ids &&
               declared.definition.weights_key == actual.definition.weights_key &&
               declared.definition.keypoint_definition_key ==
                 actual.definition.keypoint_definition_key &&
               declared.input_size.width == actual.input_size.width &&
               declared.input_size.height == actual.input_size.height;
      };
    const PreparedVariant * prepared_variant = nullptr;
    bool key_with_wrong_asset = false;
    for (const auto & candidate : prepared) {
      if (candidate.asset.variant_key != asset.variant_key) continue;
      if (!same_declared_asset(asset, candidate.asset)) {
        key_with_wrong_asset = true;
        break;
      }
      prepared_variant = &candidate;
      break;
    }
    if (key_with_wrong_asset) {
      // 同 key 但权重/点义/物理模型/布局漂移：不得借用另一份资产的准备结果。
      issues.push_back(
        {"predictive_roi.resolution.variants",
         "variant '" + asset.variant_key +
           "' prepared asset does not match the declared model/weights/keypoints/size"});
      continue;
    }
    if (prepared_variant == nullptr) {
      issues.push_back(
        {"predictive_roi.resolution.variants",
         "variant '" + asset.variant_key + "' has no prepared runtime instance"});
      continue;
    }
    if (!prepared_variant->compiled) {
      issues.push_back(
        {"predictive_roi.resolution.variants",
         "variant '" + asset.variant_key + "' failed to load/compile"});
    }
    if (!prepared_variant->warmed_up) {
      issues.push_back(
        {"predictive_roi.resolution.variants",
         "variant '" + asset.variant_key + "' has no successful warm-up"});
    }
    if (!prepared_variant->decoder_verified) {
      issues.push_back(
        {"predictive_roi.resolution.variants",
         "variant '" + asset.variant_key + "' has no verified output-shape/decoder mapping"});
    }
    if (!compatible_input_shape(asset.input_size, prepared_variant->actual_input_shape)) {
      issues.push_back(
        {"predictive_roi.resolution.variants",
         "variant '" + asset.variant_key +
           "' actual input tensor does not match its declared input size"});
    }
    if (prepared_variant->actual_output_shapes.size() != 1) {
      issues.push_back(
        {"predictive_roi.resolution.variants",
         "variant '" + asset.variant_key + "' does not have exactly one decoded output"});
    } else {
      const auto & shape = prepared_variant->actual_output_shapes[0];
      if (!decoder_matches_shape(kind, shape)) {
        issues.push_back(
          {"predictive_roi.resolution.variants",
           "variant '" + asset.variant_key + "' actual output shape is not compatible with " +
             decoder_name(kind) + " decoder"});
      }
    }

    if (asset.variant_key == config.full_search_variant_key) {
      if (asset.input_size.width != 640 || asset.input_size.height != 640) {
        issues.push_back(
          {"predictive_roi.resolution.full_search_variant_key",
           "the full-search fallback must be a real 640x640 variant"});
      } else {
        has_full_640 = true;
      }
    }
  }

  if (!config.full_search_variant_key.empty() && !has_full_640) {
    issues.push_back(
      {"predictive_roi.resolution.full_search_variant_key",
       "full-search variant key does not resolve to a compiled 640x640 instance"});
  }

  return issues;
}

ResolutionDecision choose_roi_and_input(
  const FrameContext & frame, const RoiBoundsResult & bounds,
  const ProjectedFeatureScale & projected_scale,
  const ResolutionEvidence & previous_quality, const ResolutionState & state,
  const std::vector<PreparedVariant> & prepared, const ResolutionConfig & config)
{
  ResolutionDecision decision;
  decision.key = frame.key;
  decision.bounds = bounds;
  decision.network_size = ImageSize{640, 640};

  // 只有"配置声明的资产"与"准备实例"逐字段一致时才可使用；
  // 同 key 但权重/点义/尺寸/布局/路径漂移视为资产不一致，一律拒绝。
  const auto same_asset = [](const ModelVariantAsset & declared, const ModelVariantAsset & actual) {
    return declared.variant_key == actual.variant_key &&
           declared.model_path == actual.model_path &&
           declared.semantic_weights_key == actual.semantic_weights_key &&
           declared.output_layout_key == actual.output_layout_key &&
           declared.physical_point_ids == actual.physical_point_ids &&
           declared.definition.weights_key == actual.definition.weights_key &&
           declared.definition.keypoint_definition_key ==
             actual.definition.keypoint_definition_key &&
           declared.input_size.width == actual.input_size.width &&
           declared.input_size.height == actual.input_size.height;
  };
  const auto find_variant = [&prepared, &same_asset, &config](
                              const std::string & key) -> const PreparedVariant * {
    const ModelVariantAsset * declared = nullptr;
    for (const auto & asset : config.variants) {
      if (asset.variant_key == key) {
        declared = &asset;
        break;
      }
    }
    if (declared == nullptr) return nullptr;
    for (const auto & variant : prepared) {
      if (variant.asset.variant_key != key) continue;
      if (!same_asset(*declared, variant.asset)) return nullptr;
      return &variant;
    }
    return nullptr;
  };

  const PreparedVariant * full = find_variant(config.full_search_variant_key);

  if (!config.enabled) {
    // 消融：关闭档位时只返回原 ROI；不改变 bounds，也不选择其他实例。
    decision.variant_key = config.full_search_variant_key;
    if (full != nullptr) decision.network_size = full->asset.input_size;
    decision.reason = Reason::roi_disabled;
    return decision;
  }

  // 先检查全图兜底实例是否存在：这是后端能力问题，而不是配置问题。
  if (full == nullptr) {
    decision.reason = Reason::unsupported_backend;
    decision.variant_key.clear();
    return decision;
  }

  const auto issues = validate_resolution_assets(config, prepared);
  if (!issues.empty()) {
    decision.reason = Reason::invalid_configuration;
    decision.variant_key.clear();
    return decision;
  }

  if (
    bounds.key.stream_epoch != frame.key.stream_epoch ||
    bounds.key.frame_id != frame.key.frame_id) {
    decision.reason = Reason::frame_mismatch;
    return decision;
  }

  // 全图始终可用；ROI 不合法时只能退回它，不能使用未准备的档位。
  if (full == nullptr || !full->compiled || !full->warmed_up || !full->decoder_verified) {
    decision.reason = Reason::unsupported_backend;
    return decision;
  }
  const auto & full_asset = full->asset;
  decision.network_size = full_asset.input_size;

  if (!bounds.crop.has_value()) {
    decision.variant_key = full_asset.variant_key;
    decision.reason = bounds.reason != Reason::none ? bounds.reason : Reason::invalid_roi;
    return decision;
  }

  const auto & crop = *bounds.crop;
  if (crop.width <= 0 || crop.height <= 0) {
    decision.variant_key = full_asset.variant_key;
    decision.reason = Reason::invalid_roi;
    return decision;
  }

  // 投影尺度必须属于**本帧**：旧帧的尺度不能拿来给新帧选档位。
  if (
    projected_scale.key.stream_epoch != frame.key.stream_epoch ||
    projected_scale.key.frame_id != frame.key.frame_id) {
    // 旧帧/旧流的尺度不得参与本帧选档：明确拒绝，只退回已声明的全图 640，
    // 绝不使用一个可能不再适用的小档位。
    decision.variant_key = full_asset.variant_key;
    decision.network_size = full_asset.input_size;
    decision.reason = Reason::frame_mismatch;
    return decision;
  }

  // 没有本帧预测特征跨度就退回全图 640；不拿历史检测质量决定本帧输入。
  if (!projected_scale.minimum_span_original_px.has_value() ||
      !finite(*projected_scale.minimum_span_original_px) ||
      *projected_scale.minimum_span_original_px <= 0) {
    decision.variant_key = full_asset.variant_key;
    decision.reason = Reason::invalid_projection;
    return decision;
  }

  // 上一轮质量必须在时效内、代次一致，且只能来自已经发生的观测。
  double quality_required_original_px = 0.0;
  // 只有**同一流**内已完成的观测才能影响本帧；换流后旧质量一律作废。
  const bool previous_quality_in_stream =
    previous_quality.key.stream_epoch == frame.key.stream_epoch &&
    previous_quality.key.frame_id != 0 &&
    previous_quality.key.frame_id < frame.key.frame_id;
  if (
    previous_quality_in_stream && config.maximum_quality_age.has_value() &&
    previous_quality.observation_time != TimePoint{} &&
    previous_quality.observation_time <= frame.timing.image_time &&
    previous_quality.target_generation == projected_scale.target_generation &&
    frame.timing.image_time - previous_quality.observation_time <= *config.maximum_quality_age) {
    if (previous_quality.localization_error_original_px.has_value() &&
        finite(*previous_quality.localization_error_original_px) &&
        *previous_quality.localization_error_original_px > 0) {
      quality_required_original_px = *previous_quality.localization_error_original_px;
    }
  }

  const double required_network_px =
    config.minimum_feature_span_network_px.value_or(0.0);
  if (!(required_network_px > 0)) {
    decision.variant_key = full_asset.variant_key;
    decision.reason = Reason::invalid_configuration;
    return decision;
  }

  struct Candidate
  {
    const PreparedVariant * variant = nullptr;
    double network_span = 0;
    double required = 0;
    bool meets = false;
  };

  std::vector<Candidate> candidates;
  // 只遍历**配置允许列表**，且实例必须与声明资产逐字段一致。
  // 未声明的 prepared 实例（如 undeclared64）永远不进候选集。
  for (const auto & declared_asset : config.variants) {
    const PreparedVariant * matched = find_variant(declared_asset.variant_key);
    if (matched == nullptr) continue;
    const PreparedVariant & variant = *matched;
    if (
      !variant.compiled || !variant.warmed_up || !variant.decoder_verified ||
      variant.asset.input_size.width <= 0 || variant.asset.input_size.height <= 0) {
      continue;
    }
    // 同 key 漂移已经由 find_variant 排除；这里再核对物理 ID/解码契约。
    if (
      variant.actual_output_shapes.size() != 1 ||
      !decoder_matches_shape(
        decoder_kind(variant.asset.output_layout_key), variant.actual_output_shapes[0])) {
      continue;
    }
    const double scale_x = static_cast<double>(variant.asset.input_size.width) / crop.width;
    const double scale_y = static_cast<double>(variant.asset.input_size.height) / crop.height;
    const double scale = std::min(scale_x, scale_y);
    if (!finite(scale) || scale <= 0) continue;

    Candidate candidate;
    candidate.variant = &variant;
    candidate.network_span = *projected_scale.minimum_span_original_px * scale;
    // “上一轮真实质量”只能提高门槛：定位误差大的目标需要更大的网络像素。
    candidate.required = std::max(required_network_px, quality_required_original_px * scale);
    candidate.meets = candidate.network_span >= candidate.required;
    candidates.push_back(candidate);
  }

  if (candidates.empty()) {
    decision.variant_key = full_asset.variant_key;
    decision.reason = Reason::unsupported_backend;
    return decision;
  }

  // 档位偏好只在**同一代次、同一条流**内有效；否则视为没有当前档位，
  // 新目标/新流不继承旧目标的滞回与保持时间。
  const bool same_generation =
    state.target_generation != 0 &&
    state.target_generation == projected_scale.target_generation;
  const bool same_stream =
    state.stream_epoch == frame.key.stream_epoch;
  const bool preference_valid = same_generation && same_stream;
  const auto is_current = [&state, preference_valid](const Candidate & candidate) {
    return preference_valid && !state.active_variant_key.empty() &&
           candidate.variant->asset.variant_key == state.active_variant_key;
  };

  const Candidate * current = nullptr;
  for (const auto & candidate : candidates) {
    if (is_current(candidate)) {
      current = &candidate;
      break;
    }
  }

  // 保持时间按真实时刻，不用帧计数。代次/流改变或首帧不继承旧档位。
  bool hold_active = false;
  if (
    current != nullptr && preference_valid &&
    config.minimum_hold_time.has_value() && state.last_switch_time.has_value()) {
    const Seconds held = frame.timing.image_time - *state.last_switch_time;
    hold_active = held.count() >= 0 && held < *config.minimum_hold_time;
  }

  const auto candidate_area = [](const Candidate & candidate) {
    const auto & size = candidate.variant->asset.input_size;
    return static_cast<std::int64_t>(size.width) * size.height;
  };

  // 1) 当前档位仍满足门槛且在保持时间内：保持，不因细微变化来回切档。
  if (current != nullptr && current->meets && hold_active) {
    decision.variant_key = current->variant->asset.variant_key;
    decision.network_size = current->variant->asset.input_size;
    decision.reason = Reason::none;
    return decision;
  }

  // 2) 选择“满足门槛的最小输入面积”档位；全图 640 是最后兜底。
  const Candidate * best = nullptr;
  for (const auto & candidate : candidates) {
    if (!candidate.meets) continue;
    if (best == nullptr || candidate_area(candidate) < candidate_area(*best)) {
      best = &candidate;
    }
  }

  // 3) 从小档位向大档位切换不需要滞回；向更小档位切换必须留出滞回余量。
  if (current != nullptr && best != nullptr && candidate_area(*best) < candidate_area(*current)) {
    const double ratio = config.switch_hysteresis_ratio.value_or(0.0);
    const double required = best->required * (1.0 + ratio);
    if (best->network_span < required) {
      // 统计上仍可能够用，但为避免抖动用当前档位。
      if (current->meets) {
        decision.variant_key = current->variant->asset.variant_key;
        decision.network_size = current->variant->asset.input_size;
        decision.reason = Reason::none;
        return decision;
      }
    }
  }

  if (best == nullptr) {
    // 目标太小，没有档位满足网络像素要求：仍然使用全图 640，由上层决定是否可用。
    decision.variant_key = full_asset.variant_key;
    decision.network_size = full_asset.input_size;
    decision.reason = Reason::none;
    return decision;
  }

  decision.variant_key = best->variant->asset.variant_key;
  decision.network_size = best->variant->asset.input_size;
  decision.reason = Reason::none;
  return decision;
}

}  // namespace auto_aim::roi
