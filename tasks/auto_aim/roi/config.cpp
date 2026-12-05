// M00 实现：predictive_roi 配置解析与启动期校验。
//
// 覆盖符号：
//   roi::load_config / roi::validate_config / roi::validate_sample_config
//   roi::load_pipeline_config / roi::validate_pipeline_config
//
// 契约（CONTRACT_DECISIONS v1, D-7 / D-7b）：
//   1. 配置合法性（启动期一次）与本帧资格（逐帧）是两件事；本文件只负责前者。
//   2. 缺失的 optional 阈值保持空；enabled=true 时缺失 = 启动失败，不是用默认值补齐。
//   3. 非法组合（upstream + ROI=true）、不支持的后端、未编译的 G4 一律显式拒绝。
//   4. 重复键、类型错误、非有限值、越界值全部成为 ConfigIssue。
//   5. unconfirmed 几何不会被解析升级为 confirmed。

#include "config.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "config_yaml.hpp"
#include "pipeline.hpp"
#include "tasks/auto_aim/core/time_alignment.hpp"

namespace auto_aim::roi
{
namespace config_yaml
{

void Diag::add(std::string field, std::string message)
{
  issues.push_back(ConfigIssue{std::move(field), std::move(message)});
}

bool present(const YAML::Node & node, const char * key)
{
  if (!node.IsMap()) return false;
  const YAML::Node value = node[key];
  return value.IsDefined() && !value.IsNull();
}

namespace
{

// 一个键在同一个 map 中出现了几次。yaml-cpp 允许重复键，必须自己数。
std::size_t key_occurrences(const YAML::Node & node, const std::string & key)
{
  std::size_t count = 0;
  for (auto it = node.begin(); it != node.end(); ++it)
  {
    if (it->first.IsScalar() && it->first.as<std::string>() == key) ++count;
  }
  return count;
}

}  // namespace

void collect_duplicate_keys(const YAML::Node & node, const std::string & path, Diag & diag)
{
  if (node.IsMap())
  {
    for (auto it = node.begin(); it != node.end(); ++it)
    {
      if (!it->first.IsScalar()) continue;
      const std::string key = it->first.as<std::string>();
      const std::string child_path = path.empty() ? key : path + "." + key;
      if (key_occurrences(node, key) > 1)
      {
        diag.add(child_path, "duplicate key: 同一节点内重复定义，配置含义不确定");
      }
      collect_duplicate_keys(it->second, child_path, diag);
    }
  }
  else if (node.IsSequence())
  {
    for (std::size_t i = 0; i < node.size(); ++i)
      collect_duplicate_keys(node[i], path + "[" + std::to_string(i) + "]", diag);
  }
}

std::optional<double> read_double(
  const YAML::Node & node, const char * key, Diag & diag, const std::string & path)
{
  if (!present(node, key)) return std::nullopt;
  const std::string field = path + "." + key;
  try
  {
    const double value = node[key].as<double>();
    if (!std::isfinite(value))
    {
      diag.add(field, "must be a finite number");
      return std::nullopt;
    }
    return value;
  }
  catch (const std::exception &)
  {
    diag.add(field, "must be a number");
    return std::nullopt;
  }
}

std::optional<double> read_seconds_ms(
  const YAML::Node & node, const char * key, Diag & diag, const std::string & path)
{
  const auto ms = read_double(node, key, diag, path);
  if (!ms.has_value()) return std::nullopt;
  return *ms / 1000.0;
}

std::optional<core::Seconds> read_duration_ms(
  const YAML::Node & node, const char * key, Diag & diag, const std::string & path)
{
  const auto seconds = read_seconds_ms(node, key, diag, path);
  if (!seconds.has_value()) return std::nullopt;
  return core::Seconds{*seconds};
}

std::optional<int> read_int(
  const YAML::Node & node, const char * key, Diag & diag, const std::string & path)
{
  if (!present(node, key)) return std::nullopt;
  const std::string field = path + "." + key;
  try
  {
    return node[key].as<int>();
  }
  catch (const std::exception &)
  {
    diag.add(field, "must be an integer");
    return std::nullopt;
  }
}

std::optional<std::uint64_t> read_u64(
  const YAML::Node & node, const char * key, Diag & diag, const std::string & path)
{
  if (!present(node, key)) return std::nullopt;
  const std::string field = path + "." + key;
  try
  {
    const long long raw = node[key].as<long long>();
    if (raw < 0)
    {
      diag.add(field, "must be a non-negative integer");
      return std::nullopt;
    }
    return static_cast<std::uint64_t>(raw);
  }
  catch (const std::exception &)
  {
    diag.add(field, "must be a non-negative integer");
    return std::nullopt;
  }
}

bool read_bool(
  const YAML::Node & node, const char * key, bool fallback, Diag & diag,
  const std::string & path)
{
  if (!present(node, key)) return fallback;
  try
  {
    return node[key].as<bool>();
  }
  catch (const std::exception &)
  {
    diag.add(path + "." + key, "must be a boolean");
    return fallback;
  }
}

std::string read_string(
  const YAML::Node & node, const char * key, std::string fallback, Diag & diag,
  const std::string & path)
{
  if (!present(node, key)) return fallback;
  try
  {
    return node[key].as<std::string>();
  }
  catch (const std::exception &)
  {
    diag.add(path + "." + key, "must be a string");
    return fallback;
  }
}

YAML::Node load_yaml_root(const std::string & config_path)
{
  YAML::Node root;
  try
  {
    root = YAML::LoadFile(config_path);
  }
  catch (const YAML::Exception & error)
  {
    throw std::runtime_error(
      "cannot parse yaml '" + config_path + "': " + std::string(error.what()));
  }
  if (!root.IsMap())
    throw std::runtime_error("yaml '" + config_path + "' must have a mapping at the top level");
  return root;
}

}  // namespace config_yaml

// ===========================================================================
// 枚举解码：字符串 -> 枚举。未知字符串必须报错，不能落到某个"默认"值。
// ===========================================================================
namespace
{

using config_yaml::Diag;

bool decode_profile(const std::string & text, core::ExecutionProfile & out)
{
  if (text == "upstream_reference")
  {
    out = core::ExecutionProfile::upstream_reference;
    return true;
  }
  if (text == "corrected_baseline")
  {
    out = core::ExecutionProfile::corrected_baseline;
    return true;
  }
  return false;
}

bool decode_time_policy(const std::string & text, core::TimePolicy & out)
{
  if (text == "require_verified")
  {
    out = core::TimePolicy::require_verified;
    return true;
  }
  if (text == "bounded_receive_time_compatibility")
  {
    out = core::TimePolicy::bounded_receive_time_compatibility;
    return true;
  }
  return false;
}

bool decode_geometry_policy(const std::string & text, core::GeometryPolicy & out)
{
  if (text == "require_confirmed")
  {
    out = core::GeometryPolicy::require_confirmed;
    return true;
  }
  if (text == "allow_legacy_reference")
  {
    out = core::GeometryPolicy::allow_legacy_reference;
    return true;
  }
  return false;
}

bool decode_geometry_use(const std::string & text, core::GeometryUse & out)
{
  if (text == "deployment")
  {
    out = core::GeometryUse::deployment;
    return true;
  }
  if (text == "legacy_compatibility_experiment")
  {
    out = core::GeometryUse::legacy_compatibility_experiment;
    return true;
  }
  return false;
}

bool decode_corner_refinement(const std::string & text, observation::CornerRefinementPolicy & out)
{
  if (text == "detector_only")
  {
    out = observation::CornerRefinementPolicy::detector_only;
    return true;
  }
  if (text == "legacy_lightbar")
  {
    out = observation::CornerRefinementPolicy::legacy_lightbar;
    return true;
  }
  return false;
}

bool decode_boundary_model(const std::string & text, BoundaryModel & out)
{
  if (text == "conservative_envelope")
  {
    out = BoundaryModel::conservative_envelope;
    return true;
  }
  if (text == "calibrated_linearized")
  {
    out = BoundaryModel::calibrated_linearized;
    return true;
  }
  return false;
}

bool decode_geometry_evidence(const std::string & text, core::GeometryEvidence & out)
{
  if (text == "unconfirmed")
  {
    out = core::GeometryEvidence::unconfirmed;
    return true;
  }
  if (text == "legacy_reference")
  {
    out = core::GeometryEvidence::legacy_reference;
    return true;
  }
  if (text == "confirmed")
  {
    out = core::GeometryEvidence::confirmed;
    return true;
  }
  return false;
}

}  // namespace

// ===========================================================================
// predictive_roi 段
// ===========================================================================
namespace config_yaml
{

RoiConfig parse_roi_config(const YAML::Node & node, Diag & diag)
{
  RoiConfig config;
  const std::string path = "predictive_roi";
  if (!node.IsDefined() || node.IsNull()) return config;
  if (!node.IsMap())
  {
    diag.add(path, "must be a mapping");
    return config;
  }

  config.enabled = read_bool(node, "enabled", false, diag, path);
  config.max_prior_age = read_duration_ms(node, "max_prior_age_ms", diag, path);
  config.max_prediction_dt = read_duration_ms(node, "max_prediction_dt_ms", diag, path);
  config.recover_after_miss = read_duration_ms(node, "recover_after_miss_ms", diag, path);
  config.global_search_interval =
    read_duration_ms(node, "global_search_interval_ms", diag, path);
  config.padding_ratio = read_double(node, "padding_ratio", diag, path);
  config.min_padding_px = read_int(node, "min_padding_px", diag, path);
  config.max_crop_area_ratio = read_double(node, "max_crop_area_ratio", diag, path);
  config.min_camera_depth_m = read_double(node, "min_camera_depth_m", diag, path);
  config.miss_expansion_px_per_second =
    read_double(node, "miss_expansion_px_per_second", diag, path);

  // min_crop_size 由 width/height 两个标量表达；只有两者都给出才算完整。
  const auto min_w = read_int(node, "min_crop_width", diag, path);
  const auto min_h = read_int(node, "min_crop_height", diag, path);
  if (min_w.has_value() && min_h.has_value())
    config.min_crop_size = core::ImageSize{*min_w, *min_h};
  else if (min_w.has_value() || min_h.has_value())
  {
    diag.add(
      path + ".min_crop_width/min_crop_height",
      "min_crop width and height must be provided together");
  }

  // fixed_network_* 描述已核实的后端能力；缺省沿用头文件声明的 640×640。
  const auto net_w = read_int(node, "fixed_network_width", diag, path);
  const auto net_h = read_int(node, "fixed_network_height", diag, path);
  if (net_w.has_value() && net_h.has_value())
    config.fixed_network_size = core::ImageSize{*net_w, *net_h};
  else if (net_w.has_value() || net_h.has_value())
  {
    diag.add(
      path + ".fixed_network_width/fixed_network_height",
      "fixed network width and height must be provided together");
  }

  return config;
}

SampleConfig parse_sample_config(const YAML::Node & node, Diag & diag)
{
  SampleConfig config;
  const std::string path = "roi_samples";
  if (!node.IsDefined() || node.IsNull()) return config;
  if (!node.IsMap())
  {
    diag.add(path, "must be a mapping");
    return config;
  }

  config.enabled = read_bool(node, "enabled", false, diag, path);
  config.output_directory = read_string(node, "output_directory", "", diag, path);
  config.max_total_bytes = read_u64(node, "max_total_bytes", diag, path).value_or(0);
  config.max_events = read_u64(node, "max_events", diag, path).value_or(0);
  config.max_buffer_bytes = read_u64(node, "max_buffer_bytes", diag, path).value_or(0);
  config.max_buffer_frames = read_u64(node, "max_buffer_frames", diag, path).value_or(0);
  config.min_event_interval = read_duration_ms(node, "min_event_interval_ms", diag, path);
  config.pre_event_duration = read_duration_ms(node, "pre_event_duration_ms", diag, path);
  config.post_event_duration = read_duration_ms(node, "post_event_duration_ms", diag, path);
  config.low_confidence_threshold =
    read_double(node, "low_confidence_threshold", diag, path);

  // 显式写 0 与没写都得到 0，但对采样上限语义不同：写 0 表示"不允许写盘"，
  // 没写表示"未配置"。enabled=true 时两者都应被 validate_sample_config 拒绝。
  return config;
}

PipelineConfig parse_pipeline_config(const YAML::Node & root, Diag & diag)
{
  PipelineConfig config;

  // --- pipeline 段：profile / revision ---
  if (const YAML::Node pipeline = root["pipeline"]; pipeline.IsDefined() && pipeline.IsMap())
  {
    const std::string profile_text =
      read_string(pipeline, "profile", "upstream_reference", diag, "pipeline");
    if (!decode_profile(profile_text, config.profile))
      diag.add("pipeline.profile", "unknown profile '" + profile_text + "'");
    config.revision = read_string(pipeline, "revision", "", diag, "pipeline");
  }
  else
  {
    // 没有 pipeline 段时保持 upstream_reference 默认，这是安全的（原路径）。
    config.revision = "unversioned";
  }

  // --- frame_policy 段 ---
  if (const YAML::Node policy = root["frame_policy"]; policy.IsDefined() && policy.IsMap())
  {
    const std::string obs = read_string(
      policy, "observation_time_policy", "require_verified", diag, "frame_policy");
    if (!decode_time_policy(obs, config.frame_policy.observation_time_policy))
      diag.add("frame_policy.observation_time_policy", "unknown time policy '" + obs + "'");

    const std::string crop = read_string(
      policy, "crop_time_policy", "require_verified", diag, "frame_policy");
    if (!decode_time_policy(crop, config.frame_policy.crop_time_policy))
      diag.add("frame_policy.crop_time_policy", "unknown time policy '" + crop + "'");

    config.frame_policy.max_pose_age = read_duration_ms(policy, "max_pose_age_ms", diag, "frame_policy");
    config.frame_policy.max_imu_sample_age = read_duration_ms(policy, "max_imu_sample_age_ms", diag, "frame_policy");
    config.frame_policy.max_imu_interpolation_span = read_duration_ms(policy, "max_imu_interpolation_span_ms", diag, "frame_policy");
    config.frame_policy.max_alignment_error =
      read_duration_ms(policy, "max_alignment_error_ms", diag, "frame_policy");
    config.frame_policy.max_processing_age =
      read_duration_ms(policy, "max_processing_age_ms", diag, "frame_policy");
  }

  // --- association 段 ---
  if (const YAML::Node assoc = root["association"]; assoc.IsDefined() && assoc.IsMap())
  {
    auto & target = config.association;
    target.nis_upper_probability = read_double(assoc, "nis_upper_probability", diag, "association");
    target.max_reprojection_error_px =
      read_double(assoc, "max_reprojection_error_px", diag, "association");
    target.min_camera_depth_m = read_double(assoc, "min_camera_depth_m", diag, "association");
    target.max_observation_age =
      read_duration_ms(assoc, "max_observation_age_ms", diag, "association");
    target.retain_class_evidence =
      read_bool(assoc, "retain_class_evidence", true, diag, "association");
    target.class_compatibility_policy_key =
      read_string(assoc, "class_compatibility_policy_key", "", diag, "association");
  }

  // --- geometry 段 ---
  // 关键约束：这里只读取显式声明的证据级别，绝不把 unconfirmed 提升为 confirmed。
  if (const YAML::Node geometry = root["geometry"]; geometry.IsDefined() && geometry.IsMap())
  {
    auto & target = config.geometry;
    const std::string policy_text =
      read_string(geometry, "policy", "require_confirmed", diag, "geometry");
    if (!decode_geometry_policy(policy_text, target.policy))
      diag.add("geometry.policy", "unknown geometry policy '" + policy_text + "'");

    const std::string use_text =
      read_string(geometry, "use", "deployment", diag, "geometry");
    if (!decode_geometry_use(use_text, target.use))
      diag.add("geometry.use", "unknown geometry use '" + use_text + "'");

    target.compatibility_dataset_key =
      read_string(geometry, "compatibility_dataset_key", "", diag, "geometry");
    target.catalog.revision = read_string(geometry, "catalog_revision", "", diag, "geometry");

    if (const YAML::Node definitions = geometry["definitions"];
        definitions.IsDefined() && definitions.IsSequence())
    {
      for (std::size_t i = 0; i < definitions.size(); ++i)
      {
        const YAML::Node entry = definitions[i];
        const std::string path = "geometry.definitions[" + std::to_string(i) + "]";
        if (!entry.IsMap())
        {
          diag.add(path, "must be a mapping");
          continue;
        }
        core::ArmorGeometry armor;
        armor.definition_key = read_string(entry, "definition_key", "", diag, path);
        armor.compatible_observation.weights_key = read_string(entry, "weights_key", "", diag, path);
        armor.compatible_observation.keypoint_definition_key =
          read_string(entry, "keypoint_definition_key", "", diag, path);
        const auto feature = read_string(entry, "feature_kind", "unspecified", diag, path);
        if (feature == "legacy_lightbar_endpoints") armor.feature_kind = core::FeatureKind::legacy_lightbar_endpoints;
        else if (feature == "rigid_panel_corners") armor.feature_kind = core::FeatureKind::rigid_panel_corners;
        else if (feature == "fixed_markers") armor.feature_kind = core::FeatureKind::fixed_markers;
        else if (feature == "indexed_emitters") armor.feature_kind = core::FeatureKind::indexed_emitters;
        else if (feature != "unspecified") diag.add(path + ".feature_kind", "unknown feature kind");
        armor.class_mapping_key = read_string(entry, "class_mapping_key", "", diag, path);
        armor.rigid_frame_key = read_string(entry, "rigid_frame_key", "", diag, path);
        armor.armor_name = read_string(entry, "armor_name", "", diag, path);
        armor.armor_type = read_string(entry, "armor_type", "", diag, path);
        armor.target_model_revision =
          read_string(entry, "target_model_revision", "", diag, path);
        armor.evidence_key = read_string(entry, "evidence_key", "", diag, path);
        armor.pitch_rad = read_double(entry, "pitch_rad", diag, path);

        const std::string evidence_text =
          read_string(entry, "evidence", "unconfirmed", diag, path);
        if (!decode_geometry_evidence(evidence_text, armor.evidence))
          diag.add(path + ".evidence", "unknown geometry evidence '" + evidence_text + "'");

        // 物点与 ROI 支撑点：缺省保持空。空 = 未配置，不是"零个点合法"。
        if (const YAML::Node points = entry["pnp_object_points"];
            points.IsDefined() && points.IsSequence())
        {
          for (std::size_t j = 0; j < points.size(); ++j)
          {
            const YAML::Node point = points[j];
            const std::string ppath = path + ".pnp_object_points[" + std::to_string(j) + "]";
            const YAML::Node xyz = point.IsMap() ? point["position_m"] : point;
            if (!xyz.IsSequence() || xyz.size() != 3)
            {
              diag.add(ppath, "must be [x,y,z] or {id, position_m: [x,y,z]} in meters");
              continue;
            }
            try
            {
              core::ObjectFeaturePoint feature;
              // Compact sequence form explicitly uses its ordered index as ID.
              // Mapping form declares the physical ID independently of list order.
              const auto id = point.IsMap() ? read_int(point, "id", diag, ppath) :
                std::optional<int>(static_cast<int>(j));
              if (!id || *id < 0) { diag.add(ppath + ".id", "required non-negative point ID"); continue; }
              feature.id = static_cast<core::GeometryPointId>(*id);
              feature.position_armor_m = {xyz[0].as<double>(), xyz[1].as<double>(), xyz[2].as<double>()};
              for (double value : feature.position_armor_m)
              {
                if (!std::isfinite(value))
                {
                  diag.add(ppath, "must contain finite coordinates");
                  break;
                }
              }
              armor.pnp_object_points.push_back(feature);
            }
            catch (const std::exception &)
            {
              diag.add(ppath, "must be a 3-element numeric sequence");
            }
          }
        }

        if (const YAML::Node supports = entry["roi_support_points_m"];
            supports.IsDefined() && supports.IsSequence())
        {
          for (std::size_t j = 0; j < supports.size(); ++j)
          {
            const YAML::Node point = supports[j];
            const std::string spath = path + ".roi_support_points_m[" + std::to_string(j) + "]";
            if (!point.IsSequence() || point.size() != 3)
            {
              diag.add(spath, "must be a 3-element sequence [x, y, z] in meters");
              continue;
            }
            try
            {
              std::array<double, 3> xyz{
                point[0].as<double>(), point[1].as<double>(), point[2].as<double>()};
              bool finite = true;
              for (double value : xyz) finite = finite && std::isfinite(value);
              if (!finite)
              {
                diag.add(spath, "must contain finite coordinates");
                continue;
              }
              armor.roi_support_points_m.push_back(xyz);
            }
            catch (const std::exception &)
            {
              diag.add(spath, "must be a 3-element numeric sequence");
            }
          }
        }

        target.catalog.definitions.push_back(std::move(armor));
      }
    }
    else if (geometry["definitions"].IsDefined() && !geometry["definitions"].IsNull())
    {
      diag.add("geometry.definitions", "must be a sequence");
    }
  }

  // --- localization 段 ---
  if (const YAML::Node loc = root["localization"]; loc.IsDefined() && loc.IsMap())
  {
    const std::string text = read_string(loc, "corner_refinement", "detector_only", diag, "localization");
    if (!decode_corner_refinement(text, config.corner_refinement))
      diag.add("localization.corner_refinement", "unknown refinement policy '" + text + "'");
  }

  // --- predictive_roi 段 ---
  config.roi = parse_roi_config(root["predictive_roi"], diag);

  // --- G4 段：默认关闭；此处只解析，是否可用由 validate_pipeline_config 决定 ---
  if (const YAML::Node unc = root["uncertainty_roi"]; unc.IsDefined() && unc.IsMap())
  {
    auto & target = config.uncertainty;
    target.enabled = read_bool(unc, "enabled", false, diag, "uncertainty_roi");
    const std::string model_text =
      read_string(unc, "model", "conservative_envelope", diag, "uncertainty_roi");
    if (!decode_boundary_model(model_text, target.model))
      diag.add("uncertainty_roi.model", "unknown boundary model '" + model_text + "'");
    target.minimum_model_margin_px =
      read_double(unc, "minimum_model_margin_px", diag, "uncertainty_roi");
    target.sigma_multiplier = read_double(unc, "sigma_multiplier", diag, "uncertainty_roi");
    target.switch_margin_px = read_double(unc, "switch_margin_px", diag, "uncertainty_roi");
    target.recovery_hold = read_duration_ms(unc, "recovery_hold_ms", diag, "uncertainty_roi");
  }

  if (const YAML::Node schedule = root["input_schedule"];
      schedule.IsDefined() && schedule.IsMap())
  {
    auto & target = config.resolution;
    target.enabled = read_bool(schedule, "enabled", false, diag, "input_schedule");
    target.full_search_variant_key =
      read_string(schedule, "full_search_variant_key", "", diag, "input_schedule");
    target.minimum_feature_span_network_px =
      read_double(schedule, "minimum_feature_span_network_px", diag, "input_schedule");
    target.switch_hysteresis_ratio =
      read_double(schedule, "switch_hysteresis_ratio", diag, "input_schedule");
    target.minimum_hold_time = read_duration_ms(schedule, "minimum_hold_time_ms", diag, "input_schedule");
    target.maximum_quality_age =
      read_duration_ms(schedule, "maximum_quality_age_ms", diag, "input_schedule");

    if (const YAML::Node variants = schedule["variants"];
        variants.IsDefined() && variants.IsSequence())
    {
      for (std::size_t i = 0; i < variants.size(); ++i)
      {
        const YAML::Node entry = variants[i];
        const std::string path = "input_schedule.variants[" + std::to_string(i) + "]";
        if (!entry.IsMap())
        {
          diag.add(path, "must be a mapping");
          continue;
        }
        ModelVariantAsset asset;
        asset.variant_key = read_string(entry, "variant_key", "", diag, path);
        asset.model_path = read_string(entry, "model_path", "", diag, path);
        asset.semantic_weights_key = read_string(entry, "semantic_weights_key", "", diag, path);
        asset.output_layout_key = read_string(entry, "output_layout_key", "", diag, path);
        asset.definition.weights_key = read_string(entry, "weights_key", "", diag, path);
        asset.definition.keypoint_definition_key =
          read_string(entry, "keypoint_definition_key", "", diag, path);
        if (const auto ids = entry["physical_point_ids"]; ids.IsDefined()) {
          if (!ids.IsSequence() || ids.size() != 4) diag.add(path + ".physical_point_ids", "requires four fixed adapter IDs");
          else for (std::size_t j = 0; j < 4; ++j)
            asset.physical_point_ids[j] = ids[j].as<core::GeometryPointId>();
        }
        const auto w = read_int(entry, "input_width", diag, path);
        const auto h = read_int(entry, "input_height", diag, path);
        if (w.has_value() && h.has_value())
          asset.input_size = core::ImageSize{*w, *h};
        else if (w.has_value() || h.has_value())
        {
          diag.add(path + ".input_width/input_height", "input size must be given as a pair");
        }
        target.variants.push_back(std::move(asset));
      }
    }
  }

  if (const YAML::Node noise = root["measurement_noise"];
      noise.IsDefined() && noise.IsMap())
  {
    auto & target = config.noise;
    target.calibrated_noise_enabled =
      read_bool(noise, "calibrated_noise_enabled", false, diag, "measurement_noise");
    if (const YAML::Node assets = noise["assets"]; assets.IsDefined() && assets.IsSequence())
    {
      for (std::size_t i = 0; i < assets.size(); ++i)
      {
        const YAML::Node entry = assets[i];
        const std::string path = "measurement_noise.assets[" + std::to_string(i) + "]";
        if (!entry.IsMap())
        {
          diag.add(path, "must be a mapping");
          continue;
        }
        observation::NoiseCalibrationAsset asset;
        asset.calibration_key = read_string(entry, "calibration_key", "", diag, path);
        asset.independent_dataset_key =
          read_string(entry, "independent_dataset_key", "", diag, path);
        asset.definition.weights_key = read_string(entry, "weights_key", "", diag, path);
        asset.definition.keypoint_definition_key =
          read_string(entry, "keypoint_definition_key", "", diag, path);
        asset.independently_validated =
          read_bool(entry, "independently_validated", false, diag, path);
        const auto w = read_int(entry, "network_width", diag, path);
        const auto h = read_int(entry, "network_height", diag, path);
        if (w.has_value() && h.has_value()) asset.network_size = core::ImageSize{*w, *h};
        if (const YAML::Node payload = entry["payload"]; payload.IsDefined()) {
          const auto ppath = path + ".payload";
          if (!payload.IsMap()) {
            diag.add(ppath, "must be a mapping");
          } else {
            observation::NoiseModelPayload model;
            model.model_key = read_string(payload, "model_key", "", diag, ppath);
            model.evidence_key = read_string(payload, "evidence_key", "", diag, ppath);
            model.model_form = read_string(payload, "model_form", "", diag, ppath);
            model.model_version = read_string(payload, "model_version", "", diag, ppath);
            model.applicability = read_string(payload, "applicability", "", diag, ppath);
            model.measurement_order = read_string(payload, "measurement_order", "", diag, ppath);
            model.covariance_frame = read_string(payload, "covariance_frame", "", diag, ppath);
            model.units = read_string(payload, "units", "", diag, ppath);
            const auto matrix = payload["measurement_covariance"];
            bool valid = matrix.IsSequence() && matrix.size() == 4;
            if (valid) for (std::size_t row = 0; row < 4; ++row) {
              if (!matrix[row].IsSequence() || matrix[row].size() != 4) { valid = false; break; }
              for (std::size_t column = 0; column < 4; ++column) {
                try {
                  const double value = matrix[row][column].as<double>();
                  if (!std::isfinite(value)) valid = false;
                  model.measurement_covariance[row][column] = value;
                } catch (const std::exception &) { valid = false; }
              }
            }
            if (!valid) diag.add(ppath + ".measurement_covariance", "must be a finite 4x4 numeric matrix");
            asset.payload = std::move(model);
          }
        }
        target.assets.push_back(std::move(asset));
      }
    }
  }

  if (const YAML::Node local = root["local_keypoint_model"];
      local.IsDefined() && local.IsMap())
  {
    auto & target = config.localizer;
    target.enabled = read_bool(local, "enabled", false, diag, "local_keypoint_model");
    const std::string asset_path =
      read_string(local, "asset", "", diag, "local_keypoint_model");
    const auto max_inferences = read_int(local, "maximum_inferences_per_frame", diag,
                                         "local_keypoint_model");
    if (max_inferences.has_value())
    {
      if (*max_inferences < 0)
        diag.add("local_keypoint_model.maximum_inferences_per_frame", "must not be negative");
      else
        target.maximum_inferences_per_frame = static_cast<unsigned int>(*max_inferences);
    }
    if (!asset_path.empty())
    {
      observation::LocalizerAsset asset;
      asset.model_path = asset_path;
      asset.output_layout_key =
        read_string(local, "output_layout_key", "", diag, "local_keypoint_model");
      asset.definition.weights_key =
        read_string(local, "weights_key", "", diag, "local_keypoint_model");
      asset.definition.keypoint_definition_key =
        read_string(local, "keypoint_definition_key", "", diag, "local_keypoint_model");
      const auto w = read_int(local, "input_width", diag, "local_keypoint_model");
      const auto h = read_int(local, "input_height", diag, "local_keypoint_model");
      if (w.has_value() && h.has_value()) asset.input_size = core::ImageSize{*w, *h};
      target.asset = std::move(asset);
    }
  }

  return config;
}

}  // namespace config_yaml

// ===========================================================================
// 公共校验：range / 完整性 / 组合
// ===========================================================================
namespace
{

bool positive(const std::optional<core::Seconds> & value)
{
  return value.has_value() && value->count() > 0.0;
}

}  // namespace

std::vector<ConfigIssue> validate_config(const RoiConfig & config)
{
  std::vector<ConfigIssue> issues;
  const auto add = [&issues](std::string field, std::string message) {
    issues.push_back(ConfigIssue{std::move(field), std::move(message)});
  };

  // 未启用时不断言阈值：关闭是合法状态，也正是默认状态。
  if (!config.enabled)
  {
    // 即便关闭，出现负值仍是配置错误（作者明显写错了）。
    if (config.padding_ratio.has_value() && *config.padding_ratio < 0)
      add("predictive_roi.padding_ratio", "must not be negative");
    if (config.max_crop_area_ratio.has_value() &&
        (*config.max_crop_area_ratio <= 0.0 || *config.max_crop_area_ratio > 1.0))
      add("predictive_roi.max_crop_area_ratio", "must be in (0, 1]");
    return issues;
  }

  // --- 启用后：所有运行阈值必须显式存在（D-7b） ---
  struct Required
  {
    const std::optional<core::Seconds> * value;
    const char * field;
  };
  const Required required_times[] = {
    {&config.max_prior_age, "predictive_roi.max_prior_age_ms"},
    {&config.max_prediction_dt, "predictive_roi.max_prediction_dt_ms"},
    {&config.recover_after_miss, "predictive_roi.recover_after_miss_ms"},
    {&config.global_search_interval, "predictive_roi.global_search_interval_ms"},
  };
  for (const auto & entry : required_times)
  {
    if (!positive(*entry.value))
      add(entry.field, "required when predictive_roi.enabled: 必须给出正值，不能用默认值激活");
  }

  struct RequiredScalar
  {
    const std::optional<double> * value;
    const char * field;
  };
  const RequiredScalar required_scalars[] = {
    {&config.padding_ratio, "predictive_roi.padding_ratio"},
    {&config.max_crop_area_ratio, "predictive_roi.max_crop_area_ratio"},
    {&config.min_camera_depth_m, "predictive_roi.min_camera_depth_m"},
    {&config.miss_expansion_px_per_second, "predictive_roi.miss_expansion_px_per_second"},
  };
  for (const auto & entry : required_scalars)
  {
    if (!entry.value->has_value())
      add(entry.field, "required when predictive_roi.enabled: 缺失阈值不得用默认值补齐");
  }
  if (!config.min_padding_px.has_value())
    add("predictive_roi.min_padding_px", "required when predictive_roi.enabled");
  if (!config.min_crop_size.has_value())
    add("predictive_roi.min_crop_size", "required when predictive_roi.enabled");

  // --- 范围检查 ---
  if (config.padding_ratio.has_value() && *config.padding_ratio < 0.0)
    add("predictive_roi.padding_ratio", "must not be negative");
  if (config.padding_ratio.has_value() && *config.padding_ratio > 10.0)
    add("predictive_roi.padding_ratio", "must not exceed 10 (面积将放大到 100 倍以上)");
  if (config.min_padding_px.has_value() && *config.min_padding_px < 0)
    add("predictive_roi.min_padding_px", "must not be negative");
  if (config.min_crop_size.has_value() &&
      (config.min_crop_size->width <= 0 || config.min_crop_size->height <= 0))
    add("predictive_roi.min_crop_size", "width and height must be positive");
  if (config.max_crop_area_ratio.has_value() &&
      (*config.max_crop_area_ratio <= 0.0 || *config.max_crop_area_ratio > 1.0))
    add("predictive_roi.max_crop_area_ratio", "must be in (0, 1]");
  if (config.min_camera_depth_m.has_value() && *config.min_camera_depth_m <= 0.0)
    add("predictive_roi.min_camera_depth_m", "must be positive");
  if (config.miss_expansion_px_per_second.has_value() &&
      *config.miss_expansion_px_per_second < 0.0)
    add("predictive_roi.miss_expansion_px_per_second", "must not be negative");

  // G3 的实际网络固定 640×640（契约 6）。这里拒绝其他值，
  // 而不是允许配置一个"看起来支持"的尺寸却无法真正裁切。
  if (config.fixed_network_size.width != 640 || config.fixed_network_size.height != 640)
    add(
      "predictive_roi.fixed_network_width/fixed_network_height",
      "G3 requires exactly 640x640; other sizes need a verified compatible asset");

  // 恢复时间不应长于全局搜索间隔，否则"恢复"永远不会先于周期全图发生。
  if (positive(config.recover_after_miss) && positive(config.global_search_interval) &&
      config.recover_after_miss->count() > config.global_search_interval->count())
    add(
      "predictive_roi.recover_after_miss_ms",
      "must not exceed global_search_interval_ms (recovery would never trigger first)");

  // 预测时长不应超过先验年龄上限，否则会用过期先验预测过远。
  if (positive(config.max_prediction_dt) && positive(config.max_prior_age) &&
      config.max_prediction_dt->count() > config.max_prior_age->count())
    add(
      "predictive_roi.max_prediction_dt_ms",
      "must not exceed max_prior_age_ms (prediction would run on an already-stale prior)");

  return issues;
}

std::vector<ConfigIssue> validate_sample_config(const SampleConfig & config)
{
  std::vector<ConfigIssue> issues;
  const auto add = [&issues](std::string field, std::string message) {
    issues.push_back(ConfigIssue{std::move(field), std::move(message)});
  };

  if (!config.enabled)
  {
    // 禁用时不得写盘：存在输出目录或非零上限都说明配置意图不一致。
    // 这里不报错（禁用是默认状态），但 enabled=false + 上限>0 本身合法，
    // 因为上限可以在启用前先配置好。只有路径为空时才真正安全。
    return issues;
  }

  // --- 四项上限必须全部有界（契约 14） ---
  if (config.max_total_bytes == 0)
    add("roi_samples.max_total_bytes", "required when roi_samples.enabled: 磁盘字节必须有上限");
  if (config.max_events == 0)
    add("roi_samples.max_events", "required when roi_samples.enabled: 事件数必须有上限");
  if (config.max_buffer_bytes == 0)
    add("roi_samples.max_buffer_bytes", "required when roi_samples.enabled: 内存字节必须有上限");
  if (config.max_buffer_frames == 0)
    add("roi_samples.max_buffer_frames", "required when roi_samples.enabled: 帧数必须有上限");

  if (config.output_directory.empty())
    add("roi_samples.output_directory", "required when roi_samples.enabled");

  // 缓冲区必须能容纳磁盘上限，否则永远无法把事件落盘。
  if (config.max_buffer_bytes > 0 && config.max_total_bytes > 0 &&
      config.max_buffer_bytes > config.max_total_bytes)
    add("roi_samples.max_buffer_bytes", "must not exceed max_total_bytes");

  // 前后片段时长必须显式给出，否则"失败片段"无法界定。
  if (!config.pre_event_duration.has_value() || config.pre_event_duration->count() < 0.0)
    add("roi_samples.pre_event_duration_ms", "required and non-negative when enabled");
  if (!config.post_event_duration.has_value() || config.post_event_duration->count() < 0.0)
    add("roi_samples.post_event_duration_ms", "required and non-negative when enabled");

  if (config.low_confidence_threshold.has_value() &&
      (*config.low_confidence_threshold < 0.0 || *config.low_confidence_threshold > 1.0))
    add("roi_samples.low_confidence_threshold", "must be in [0, 1]");

  if (config.min_event_interval.has_value() && config.min_event_interval->count() < 0.0)
    add("roi_samples.min_event_interval_ms", "must not be negative");

  return issues;
}

std::vector<ConfigIssue> validate_pipeline_config(
  const PipelineConfig & config, const BackendCapabilities & backend)
{
  std::vector<ConfigIssue> issues;
  const auto add = [&issues](std::string field, std::string message) {
    issues.push_back(ConfigIssue{std::move(field), std::move(message)});
  };

  // --- R1：upstream + ROI 组合非法（契约 12，g3_baseline_profile_regression 负例） ---
  if (config.profile == core::ExecutionProfile::upstream_reference && config.roi.enabled)
  {
    add(
      "pipeline.profile",
      "upstream_reference cannot enable predictive_roi: U 是原路径基线，ROI 属 corrected 链");
  }

  // --- R2：corrected 基线必须有真实可用的后端能力；不支持时拒绝而非降级 ---
  if (config.roi.enabled)
  {
    if (!backend.contextual_crop_supported)
    {
      add(
        "predictive_roi.enabled",
        "backend does not support contextual crop: 必须显式拒绝，不能静默退回全图");
    }
    if (backend.network_size.width != config.roi.fixed_network_size.width ||
        backend.network_size.height != config.roi.fixed_network_size.height)
    {
      add(
        "predictive_roi.fixed_network_size",
        "backend network size does not match the configured fixed input size");
    }
  }

  // --- G3 固定 640：局部网络是独立预算，不能把 640 声明改成别的尺寸 ---
  if (config.roi.fixed_network_size.width != 640 ||
      config.roi.fixed_network_size.height != 640)
  {
    add(
      "predictive_roi.fixed_network_size",
      "G3 is fixed at 640x640; local networks are a separate budget");
  }

  // --- ROI 自身校验 ---
  for (auto & issue : validate_config(config.roi)) issues.push_back(std::move(issue));

  // --- 部署用几何必须是已确认资产 ---
  if (config.geometry.use == core::GeometryUse::deployment &&
      config.geometry.policy != core::GeometryPolicy::require_confirmed)
  {
    add(
      "geometry.policy",
      "deployment use requires confirmed geometry; legacy references must not be deployed");
  }

  // --- 时间策略：corrected 基线要求时间与关联配置到位 ---
  if (config.profile == core::ExecutionProfile::corrected_baseline)
  {
    if (!config.frame_policy.max_pose_age.has_value())
      add("frame_policy.max_pose_age_ms", "required for corrected_baseline");
    if (!config.frame_policy.max_alignment_error.has_value())
      add("frame_policy.max_alignment_error_ms", "required for corrected_baseline");
    if (!config.frame_policy.max_processing_age.has_value())
      add("frame_policy.max_processing_age_ms", "required for corrected_baseline");

    if (!config.association.nis_upper_probability.has_value())
      add("association.nis_upper_probability", "required for corrected_baseline");
    if (!config.association.min_camera_depth_m.has_value())
      add("association.min_camera_depth_m", "required for corrected_baseline");
    if (!config.association.max_observation_age.has_value())
      add("association.max_observation_age_ms", "required for corrected_baseline");
    // 重投影阈值缺失时 PnP 拒绝策略无法判定，必须显式给出。
    if (!config.association.max_reprojection_error_px.has_value())
      add(
        "association.max_reprojection_error_px",
        "required for corrected_baseline: PnP 拒绝需要可验证阈值");

    if (config.revision.empty())
      add("pipeline.revision", "required for corrected_baseline: 帧内配置需要版本标识");
  }

  // --- 关联参数范围 ---
  if (config.association.nis_upper_probability.has_value() &&
      (!std::isfinite(*config.association.nis_upper_probability) ||
       *config.association.nis_upper_probability <= 0.0 ||
       *config.association.nis_upper_probability >= 1.0))
    add("association.nis_upper_probability", "must be in (0, 1)");
  if (config.association.max_reprojection_error_px.has_value() &&
      *config.association.max_reprojection_error_px <= 0.0)
    add("association.max_reprojection_error_px", "must be positive");
  if (config.association.min_camera_depth_m.has_value() &&
      *config.association.min_camera_depth_m <= 0.0)
    add("association.min_camera_depth_m", "must be positive");
  if (config.association.max_observation_age.has_value() &&
      config.association.max_observation_age->count() <= 0.0)
    add("association.max_observation_age_ms", "must be positive");

  // --- 几何：unconfirmed 不得被当作可用；legacy 只在明确实验下允许 ---
  for (const auto issue : core::validate_geometry_catalog(config.geometry))
    add("geometry", "invalid geometry catalog: " + std::to_string(static_cast<int>(issue)));
  if (config.geometry.policy == core::GeometryPolicy::allow_legacy_reference &&
      config.geometry.use != core::GeometryUse::legacy_compatibility_experiment)
  {
    add(
      "geometry.use",
      "allow_legacy_reference requires legacy_compatibility_experiment use; 不能授权部署");
  }
  if (config.geometry.use == core::GeometryUse::legacy_compatibility_experiment &&
      config.geometry.compatibility_dataset_key.empty())
  {
    add(
      "geometry.compatibility_dataset_key",
      "required for legacy experiment: 必须声明绑定的是哪一个旧数据集");
  }
  for (std::size_t i = 0; i < config.geometry.catalog.definitions.size(); ++i)
  {
    const auto & armor = config.geometry.catalog.definitions[i];
    const std::string path = "geometry.definitions[" + std::to_string(i) + "]";
    if (armor.evidence == core::GeometryEvidence::confirmed)
    {
      if (!core::evaluate_geometry_readiness(armor, config.geometry).allow_pnp)
        add(path, "confirmed geometry is not PnP-ready");
      if (armor.feature_kind == core::FeatureKind::unspecified)
        add(path + ".feature_kind", "confirmed geometry requires an explicit feature kind");
      // confirmed 必须有证据键与完整定义，否则就是"谎称已确认"。
      if (armor.evidence_key.empty())
        add(path + ".evidence_key", "confirmed geometry requires an evidence key");
      if (armor.pnp_object_points.empty())
        add(path + ".pnp_object_points", "confirmed geometry requires physical object points");
      if (armor.definition_key.empty())
        add(path + ".definition_key", "confirmed geometry requires a definition key");
    }
    if (armor.evidence == core::GeometryEvidence::legacy_reference &&
        config.geometry.policy != core::GeometryPolicy::allow_legacy_reference)
    {
      add(path + ".evidence", "legacy_reference geometry requires geometry.policy=allow_legacy_reference");
    }
    // 物点 ID 必须唯一：重复 ID 会让 PnP 对应关系不确定。
    std::vector<core::GeometryPointId> ids;
    for (const auto & point : armor.pnp_object_points) ids.push_back(point.id);
    std::sort(ids.begin(), ids.end());
    if (std::adjacent_find(ids.begin(), ids.end()) != ids.end())
      add(path + ".pnp_object_points", "physical point ids must be unique");
    // Generic geometry may describe other point sets, but the current checked
    // v5/v11 pipeline has only the declared four-corner correspondence adapter.
    if (armor.evidence != core::GeometryEvidence::unconfirmed && !ids.empty() &&
        ids != std::vector<core::GeometryPointId>{0,1,2,3})
      add(path + ".pnp_object_points", "current checked PnP adapter requires physical IDs 0,1,2,3");
  }

  // --- 灯条修正与几何证据的一致性（契约 3） ---
  if (config.corner_refinement == observation::CornerRefinementPolicy::legacy_lightbar)
  {
    if (!backend.legacy_lightbar_refinement_supported)
    {
      add(
        "localization.corner_refinement",
        "legacy_lightbar requested but backend does not support it: 必须显式拒绝");
    }
    for (std::size_t i = 0; i < config.geometry.catalog.definitions.size(); ++i)
    {
      const auto & armor = config.geometry.catalog.definitions[i];
      if (armor.evidence == core::GeometryEvidence::confirmed)
      {
        add(
          "geometry.definitions[" + std::to_string(i) + "].evidence",
          "confirmed new-screen geometry cannot use legacy_lightbar refinement");
      }
    }
  }

  // --- G4：默认关闭；启用时按真实资产/后端能力校验，不用"未构建"一刀切 ---
  // 缺资产、张量/解码未验证、后端不支持时仍然拒绝，绝不填假算法。
  for (auto & issue : validate_uncertainty_config(config.uncertainty))
    issues.push_back(std::move(issue));

  if (config.uncertainty.enabled && config.uncertainty.model == BoundaryModel::calibrated_linearized &&
      !config.uncertainty.sigma_multiplier.has_value())
    add("uncertainty.sigma_multiplier", "calibrated_linearized requires an explicit sigma multiplier");

  if (config.resolution.enabled)
  {
    if (!backend.contextual_crop_supported)
      add(
        "resolution.enabled",
        "resolution selection requires backend contextual crop support, which this build lacks");
    if (config.resolution.variants.empty())
      add("input_schedule.enabled", "enabled without any verified compatible variant asset");
    if (config.resolution.full_search_variant_key.empty())
      add("input_schedule.full_search_variant_key", "required when input_schedule.enabled");
    if (!config.resolution.minimum_feature_span_network_px.has_value())
      add("input_schedule.minimum_feature_span_network_px", "required when enabled");
    if (!config.resolution.minimum_hold_time.has_value())
      add("input_schedule.minimum_hold_time_ms", "required when enabled");
    if (!config.resolution.maximum_quality_age.has_value())
      add("input_schedule.maximum_quality_age_ms", "required when enabled");
    // 资产一致性（权重/点义/尺寸/解码）由 validate_resolution_assets 在准备阶段核对；
    // 这里只校验声明本身是否自洽。
    bool declares_full_search = false;
    for (const auto & variant : config.resolution.variants)
    {
      if (variant.variant_key == config.resolution.full_search_variant_key)
      {
        declares_full_search = true;
        if (variant.input_size.width != 640 || variant.input_size.height != 640)
          add(
            "input_schedule.full_search_variant_key",
            "the full-search fallback must be the 640x640 variant");
      }
    }
    if (!declares_full_search)
      add(
        "input_schedule.full_search_variant_key",
        "must reference one of the declared variants");
  }

  // 校准噪声：启用时必须声明资产。资产内容（独立数据集/权重/点义/尺寸绑定/
  // 独立验证）由 validate_noise_assets 在准备阶段核对，不靠一个布尔值认账。
  for (const auto & text : observation::validate_noise_assets(config.noise))
    add("measurement_noise", text);

  if (config.localizer.enabled)
  {
    if (!config.localizer.asset.has_value())
      add("local_keypoint_model.enabled", "enabled without a localizer model asset");
    if (!config.localizer.maximum_inferences_per_frame.has_value())
      add(
        "local_keypoint_model.maximum_inferences_per_frame",
        "required when enabled: G4 额外推理必须有独立预算");
    // 这里只核对声明是否自洽；是否真的编译/预热/张量匹配，必须由运行期
    // 用真实实例复核（validate_localizer_assets + LocalizerPreparation）。
    if (!config.localizer.asset.has_value()) return issues;
    const auto & asset = *config.localizer.asset;
    if (asset.model_path.empty())
      add("local_keypoint_model.model_path", "localizer asset has no model path");
    if (asset.input_size.width <= 0 || asset.input_size.height <= 0)
      add("local_keypoint_model.input_size", "localizer asset has a non-positive input size");
    if (
      asset.definition.weights_key.empty() ||
      asset.definition.keypoint_definition_key.empty())
      add(
        "local_keypoint_model.definition",
        "localizer asset has no observation definition binding");
    if (
      asset.output_layout_key.find("normalized") == std::string::npos &&
      asset.output_layout_key.find("network_absolute") == std::string::npos)
      add(
        "local_keypoint_model.output_layout_key",
        "output layout must explicitly declare normalized or network_absolute coordinates");
    if (config.corner_refinement == observation::CornerRefinementPolicy::legacy_lightbar)
      add(
        "local_keypoint_model.enabled",
        "localizer cannot be stacked with legacy_lightbar; choose exactly one corner source");
  }

  return issues;
}

// ===========================================================================
// 文件级入口
// ===========================================================================
RoiConfig load_config(const std::string & config_path)
{
  const YAML::Node root = config_yaml::load_yaml_root(config_path);
  config_yaml::Diag diag;
  config_yaml::collect_duplicate_keys(root, "", diag);
  RoiConfig config = config_yaml::parse_roi_config(root["predictive_roi"], diag);

  if (!diag.empty())
  {
    // 解析期错误（重复键/类型错误）本身就是启动失败，先于语义校验抛出。
    std::string message = "invalid predictive_roi configuration in '" + config_path + "':";
    for (const auto & issue : diag.issues)
      message += "\n  " + issue.field + ": " + issue.message;
    throw std::runtime_error(message);
  }
  return config;
}

PipelineConfig load_pipeline_config(const std::string & config_path)
{
  const YAML::Node root = config_yaml::load_yaml_root(config_path);
  config_yaml::Diag diag;
  config_yaml::collect_duplicate_keys(root, "", diag);
  PipelineConfig config = config_yaml::parse_pipeline_config(root, diag);

  if (!diag.empty())
  {
    std::string message = "invalid pipeline configuration in '" + config_path + "':";
    for (const auto & issue : diag.issues)
      message += "\n  " + issue.field + ": " + issue.message;
    throw std::runtime_error(message);
  }
  return config;
}

}  // namespace auto_aim::roi
