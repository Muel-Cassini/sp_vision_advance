// M00 实现：RuntimeConfig 的加载与启动期校验。
//
// 覆盖符号：
//   runtime::load_runtime_config / runtime::validate_runtime_config
//
// 说明：本项目不存在 runtime/configuration.hpp（CONTRACT_DECISIONS D-0），
// 声明位于 runtime/frame_processor.hpp，本文件只提供定义，不新增公共头。
//
// 契约（CONTRACT_DECISIONS v1, D-7）：
//   1. 返回拥有自身数据的不可变配置；帧处理期间不得再读全局文件。
//   2. 解析期错误（重复键/类型/未知枚举）直接抛出，不降级。
//   3. 组合错误（upstream+ROI、后端不支持、G4 未构建）由 validate_runtime_config 报告。
//   4. 缺资产项保持空/关闭，不用默认值激活 PnP、ROI 或校准。

#include "tasks/auto_aim/runtime/frame_processor.hpp"

#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "tasks/auto_aim/roi/config.hpp"
#include "tasks/auto_aim/roi/config_yaml.hpp"
#include "tasks/auto_aim/roi/pipeline.hpp"

namespace auto_aim::runtime
{
namespace
{

using roi::ConfigIssue;
using roi::config_yaml::Diag;

// --- time_calibration 段：全部保持 optional，缺证据不填零 ---
void parse_timing_calibration(const YAML::Node & node, core::TimingCalibration & out, Diag & diag)
{
  const std::string path = "time_calibration";
  if (!node.IsDefined() || node.IsNull()) return;
  if (!node.IsMap())
  {
    diag.add(path, "must be a mapping");
    return;
  }

  out.camera_receive_minus_exposure =
    roi::config_yaml::read_duration_ms(node, "camera_receive_minus_exposure_ms", diag, path);
  out.image_time_error_bound =
    roi::config_yaml::read_duration_ms(node, "image_time_error_bound_ms", diag, path);
  out.imu_receive_minus_sample =
    roi::config_yaml::read_duration_ms(node, "imu_receive_minus_sample_ms", diag, path);
  out.imu_time_error_bound =
    roi::config_yaml::read_duration_ms(node, "imu_time_error_bound_ms", diag, path);
  out.evidence_key = roi::config_yaml::read_string(node, "evidence_key", "", diag, path);
}

// --- initialization 段：未知新装甲时 model_rules 必须为空 ---
void parse_initialization(
  const YAML::Node & node, observation::InitializationConfig & out, Diag & diag)
{
  const std::string path = "initialization";
  if (!node.IsDefined() || node.IsNull()) return;
  if (!node.IsMap())
  {
    diag.add(path, "must be a mapping");
    return;
  }

  const YAML::Node rules = node["model_rules"];
  if (!rules.IsDefined() || rules.IsNull()) return;
  if (!rules.IsSequence())
  {
    diag.add(path + ".model_rules", "must be a sequence");
    return;
  }

  for (std::size_t i = 0; i < rules.size(); ++i)
  {
    const YAML::Node entry = rules[i];
    const std::string rule_path = path + ".model_rules[" + std::to_string(i) + "]";
    if (!entry.IsMap())
    {
      diag.add(rule_path, "must be a mapping");
      continue;
    }

    observation::InitialModelRule rule;
    // 模型种类必须显式声明：unknown 不是可用初值。
    const std::string kind_text =
      roi::config_yaml::read_string(entry, "model_kind", "unknown", diag, rule_path);
    if (kind_text == "normal")
      rule.model.rules.kind = core::ModelKind::normal;
    else if (kind_text == "balance")
      rule.model.rules.kind = core::ModelKind::balance;
    else if (kind_text == "outpost")
      rule.model.rules.kind = core::ModelKind::outpost;
    else if (kind_text == "base")
      rule.model.rules.kind = core::ModelKind::base;
    else if (kind_text != "unknown")
      diag.add(rule_path + ".model_kind", "unknown model kind '" + kind_text + "'");

    const auto armor_count = roi::config_yaml::read_int(entry, "armor_count", diag, rule_path);
    if (armor_count.has_value())
    {
      if (*armor_count <= 0)
        diag.add(rule_path + ".armor_count", "must be positive");
      else
        rule.model.armor_count = static_cast<std::size_t>(*armor_count);
    }

    rule.model.geometry_catalog_revision =
      roi::config_yaml::read_string(entry, "geometry_catalog_revision", "", diag, rule_path);
    rule.model.armor_name =
      roi::config_yaml::read_string(entry, "armor_name", "", diag, rule_path);
    rule.model.armor_type =
      roi::config_yaml::read_string(entry, "armor_type", "", diag, rule_path);
    rule.model.rules.revision = roi::config_yaml::read_string(entry, "revision", "", diag, rule_path);

    rule.initial_radius_m = roi::config_yaml::read_double(entry, "initial_radius_m", diag, rule_path);
    rule.evidence_key = roi::config_yaml::read_string(entry, "evidence_key", "", diag, rule_path);

    // 初始协方差：必须显式给出 11 个对角元；缺省保持 nullopt，不填零。
    const YAML::Node p0 = entry["p0_diagonal"];
    if (p0.IsDefined() && !p0.IsNull())
    {
      if (!p0.IsSequence() || p0.size() != core::state_dimension)
      {
        diag.add(
          rule_path + ".p0_diagonal",
          "must be a sequence of exactly " + std::to_string(core::state_dimension) + " numbers");
      }
      else
      {
        core::StateCovariance covariance{};
        bool ok = true;
        for (std::size_t k = 0; k < core::state_dimension; ++k)
        {
          try
          {
            const double value = p0[k].as<double>();
            if (!std::isfinite(value) || value < 0.0)
            {
              diag.add(
                rule_path + ".p0_diagonal[" + std::to_string(k) + "]",
                "must be finite and non-negative");
              ok = false;
              break;
            }
            covariance[k][k] = value;
          }
          catch (const std::exception &)
          {
            diag.add(rule_path + ".p0_diagonal[" + std::to_string(k) + "]", "must be a number");
            ok = false;
            break;
          }
        }
        if (ok) rule.initial_covariance = covariance;
      }
    }

    out.model_rules.push_back(std::move(rule));
  }
}

// --- control 段 ---
void parse_control(const YAML::Node & node, ControlPolicy & out, Diag & diag)
{
  const std::string path = "control";
  if (!node.IsDefined() || node.IsNull()) return;
  if (!node.IsMap())
  {
    diag.add(path, "must be a mapping");
    return;
  }
  out.allow_prediction_only = roi::config_yaml::read_bool(node, "allow_prediction_only", false, diag, path);
  out.maximum_observation_age =
    roi::config_yaml::read_duration_ms(node, "maximum_observation_age_ms", diag, path);
}

// --- dataset_session 段 ---
void parse_session(const YAML::Node & node, std::optional<data::SessionMetadata> & out, Diag & diag)
{
  const std::string path = "dataset_session";
  if (!node.IsDefined() || node.IsNull()) return;
  if (!node.IsMap())
  {
    diag.add(path, "must be a mapping");
    return;
  }

  data::SessionMetadata session;
  session.session_key = roi::config_yaml::read_string(node, "session_key", "", diag, path);
  session.camera_key = roi::config_yaml::read_string(node, "camera_key", "", diag, path);
  session.geometry_evidence_key =
    roi::config_yaml::read_string(node, "geometry_evidence_key", "", diag, path);

  const std::string split_text =
    roi::config_yaml::read_string(node, "split", "unassigned", diag, path);
  if (split_text == "training")
    session.split = data::DatasetSplit::training;
  else if (split_text == "validation")
    session.split = data::DatasetSplit::validation;
  else if (split_text == "test")
    session.split = data::DatasetSplit::test;
  else if (split_text == "unassigned")
    session.split = data::DatasetSplit::unassigned;
  else
    diag.add(path + ".split", "unknown dataset split '" + split_text + "'");

  // 只有显式给出 session_key 才认为该会话被声明；空 key 保持 nullopt。
  if (!session.session_key.empty()) out = std::move(session);
}

}  // namespace

std::shared_ptr<const RuntimeConfig> load_runtime_config(const std::string & config_path)
{
  const YAML::Node root = roi::config_yaml::load_yaml_root(config_path);

  Diag diag;
  roi::config_yaml::collect_duplicate_keys(root, "", diag);

  auto config = std::make_shared<RuntimeConfig>();
  config->pipeline = roi::config_yaml::parse_pipeline_config(root, diag);
  parse_timing_calibration(root["time_calibration"], config->timing, diag);
  parse_initialization(root["initialization"], config->initialization, diag);
  const auto initialization = root["initialization"];
  const auto rules = initialization.IsDefined() && initialization.IsMap() ? initialization["model_rules"] : YAML::Node{};
  for (std::size_t i = 0; i < config->initialization.model_rules.size(); ++i) {
    auto & rule = config->initialization.model_rules[i];
    const auto path = "initialization.model_rules[" + std::to_string(i) + "]";
    const auto key = roi::config_yaml::read_string(rules[i], "geometry_definition_key", "", diag, path);
    if (key.empty()) continue; // validator reports incomplete rules; detection-only remains explicit
    bool found = false;
    for (const auto & geometry : config->pipeline.geometry.catalog.definitions) {
      if (geometry.definition_key != key) continue;
      rule.model.geometry = geometry; // own the exact catalog asset, not an unbound shell
      if (rule.model.armor_name.empty()) rule.model.armor_name = geometry.armor_name;
      if (rule.model.armor_type.empty()) rule.model.armor_type = geometry.armor_type;
      if (rule.model.geometry_catalog_revision.empty())
        rule.model.geometry_catalog_revision = config->pipeline.geometry.catalog.revision;
      found = true;
      break;
    }
    if (!found) diag.add(path + ".geometry_definition_key", "not found in geometry catalog");
  }
  parse_control(root["control"], config->control, diag);
  config->samples = roi::config_yaml::parse_sample_config(root["roi_samples"], diag);
  parse_session(root["dataset_session"], config->session, diag);

  if (!diag.empty())
  {
    std::string message = "invalid runtime configuration in '" + config_path + "':";
    for (const auto & issue : diag.issues)
      message += "\n  " + issue.field + ": " + issue.message;
    throw std::runtime_error(message);
  }

  // 归一化：未给出 revision 时用文件路径标记，保证帧内持有可比较的版本标识。
  if (config->pipeline.revision.empty()) config->pipeline.revision = config_path;

  // 返回 const 视图：帧处理全程持有这一不可变版本。
  return std::shared_ptr<const RuntimeConfig>(std::move(config));
}

std::vector<roi::ConfigIssue> validate_runtime_config(
  const RuntimeConfig & config, const roi::BackendCapabilities & backend)
{
  std::vector<ConfigIssue> issues;

  // 1. pipeline/roi/geometry/G4 的组合校验复用同一实现，避免两套规则分叉。
  for (auto & issue : roi::validate_pipeline_config(config.pipeline, backend))
    issues.push_back(std::move(issue));

  const auto add = [&issues](std::string field, std::string message) {
    issues.push_back(ConfigIssue{std::move(field), std::move(message)});
  };

  if (config.pipeline.profile == core::ExecutionProfile::corrected_baseline)
    for (const auto & issue : roi::validate_backend(config.pipeline.profile, config.pipeline.roi, backend))
      issues.push_back(issue);

  for (const auto & limit : {config.pipeline.frame_policy.max_imu_sample_age,
                            config.pipeline.frame_policy.max_imu_interpolation_span})
    if (limit && (!std::isfinite(limit->count()) || limit->count() <= 0))
      add("frame_policy", "IMU sample age and interpolation span limits must be finite and positive");

  // 2. 采样配置：启用时必须四项上限齐备。
  for (auto & issue : roi::validate_sample_config(config.samples)) issues.push_back(std::move(issue));

  // 3. 采样启用时必须有明确的拍摄场次**键**，否则无法按场次分集（契约 14）。
  if (config.samples.enabled &&
      (!config.session.has_value() || config.session->session_key.empty()))
  {
    add(
      "dataset_session.session_key",
      "required when roi_samples.enabled: 必须先按拍摄场次分集，再裁剪/增强");
  }
  if (config.samples.enabled && config.session.has_value() &&
      config.session->split == data::DatasetSplit::unassigned)
  {
    add(
      "dataset_session.split",
      "must be assigned when roi_samples.enabled: 未分级样本不能进入训练集");
  }

  // 4. 时间标定：这一项最容易被人用"看起来合理"的数值填上。
  //    要求每个已给的值必须非负且带证据键；没有证据键就只能在 require_verified 下失败。
  {
    const auto & timing = config.timing;
    const bool any_value = timing.camera_receive_minus_exposure.has_value() ||
                           timing.image_time_error_bound.has_value() ||
                           timing.imu_receive_minus_sample.has_value() ||
                           timing.imu_time_error_bound.has_value();
    if (any_value && timing.evidence_key.empty())
    {
      add(
        "time_calibration.evidence_key",
        "required when any time offset is configured: 无证据的时间偏移不得当作标定");
    }
    auto check_nonneg = [&add](const std::optional<core::Seconds> & value, const char * field) {
      if (value.has_value() && value->count() < 0.0)
        add(field, "must not be negative (offset sign is explicit, not a magnitude)");
    };
    check_nonneg(timing.camera_receive_minus_exposure, "time_calibration.camera_receive_minus_exposure_ms");
    check_nonneg(timing.image_time_error_bound, "time_calibration.image_time_error_bound_ms");
    check_nonneg(timing.imu_receive_minus_sample, "time_calibration.imu_receive_minus_sample_ms");
    check_nonneg(timing.imu_time_error_bound, "time_calibration.imu_time_error_bound_ms");

    // require_verified 且无证据时，配置本身合法（可以只检测），但要明确没有 verified 资格。
    // 这不是错误，不产生 issue —— 本帧资格由 FrameEligibility 逐帧判定。
  }

  for (const auto & issue : observation::validate_initialization_config(config.initialization))
    add("initialization.model_rules", issue);
  for (const auto & rule : config.initialization.model_rules) {
    bool bound = false;
    for (const auto & geometry : config.pipeline.geometry.catalog.definitions)
      if (geometry.definition_key == rule.model.geometry.definition_key &&
          geometry.armor_name == rule.model.armor_name && geometry.armor_type == rule.model.armor_type &&
          rule.model.geometry_catalog_revision == config.pipeline.geometry.catalog.revision)
        bound = true;
    if (!bound) add("initialization.model_rules", "model rule must bind the current catalog geometry, class and revision");
  }

  // 5. 初始化规则：confirmed 必须有依据；未知量不得靠旧常数补齐（契约 2）。
  if (!config.initialization.model_rules.empty())
  {
    for (std::size_t i = 0; i < config.initialization.model_rules.size(); ++i)
    {
      const auto & rule = config.initialization.model_rules[i];
      const std::string path = "initialization.model_rules[" + std::to_string(i) + "]";
      if (rule.model.rules.kind == core::ModelKind::unknown)
        add(path + ".model_kind", "unknown model kind cannot build an initial estimate");
      if (rule.model.armor_count == 0)
        add(path + ".armor_count", "required: armor count cannot be guessed");
      if (!rule.initial_radius_m.has_value() || *rule.initial_radius_m <= 0.0)
        add(path + ".initial_radius_m", "required and positive: radius cannot be guessed");
      if (!rule.initial_covariance.has_value())
        add(path + ".p0_diagonal", "required: 11-element initial covariance must be explicit");
      if (rule.evidence_key.empty())
        add(path + ".evidence_key", "required: initialization constants need provenance");
    }
  }

  // 6. 控制策略：允许仅预测输出时必须给出最大观测年龄，否则会无限期按住旧目标。
  if (config.control.allow_prediction_only)
  {
    if (!config.control.maximum_observation_age.has_value())
      add(
        "control.maximum_observation_age_ms",
        "required when allow_prediction_only: 短漏检输出必须有明确年龄上限");
    else if (config.control.maximum_observation_age->count() <= 0.0)
      add("control.maximum_observation_age_ms", "must be positive");
  }

  // 7. 采样输出目录不得指向仓库内的正式资产/标定目录（防止误写覆盖）。
  if (config.samples.enabled)
  {
    const std::string & dir = config.samples.output_directory;
    if (dir == "assets" || dir.rfind("assets/", 0) == 0 || dir == "calibration" ||
        dir.rfind("calibration/", 0) == 0 || dir == "configs" || dir.rfind("configs/", 0) == 0)
    {
      add(
        "roi_samples.output_directory",
        "must not write into assets/configuration directories");
    }
  }

  return issues;
}

}  // namespace auto_aim::runtime
