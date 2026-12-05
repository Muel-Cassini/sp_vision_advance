// M00 审阅配置模式的真实 YAML 解析探针（bootstrap / P0）
//
// 目的：证明 configs/predictive_roi.review.yaml 的**节点名与类型**与
// RoiConfig / SampleConfig / PipelineConfig 的字段一一对应，
// 且非法组合（upstream + predictive_roi.enabled=true）在该文件里被明确标注为应拒绝。
//
// 这是「schema 对齐」检查，不是 load_config 的实现，也不是算法测试。
// 真实 load_config 由 M00 在阶段 2 实现，届时本探针保留作为回归输入。
//
// 依赖 yaml-cpp（存在时才构建；缺失时 CMake 明确报告未启用）。

#include <yaml-cpp/yaml.h>

#include <cstdio>
#include <optional>
#include <string>
#include <vector>

namespace
{

int g_failures = 0;
int g_checks = 0;

void check(bool condition, const std::string & message)
{
  ++g_checks;
  if (!condition)
  {
    ++g_failures;
    std::fprintf(stderr, "FAIL %s\n", message.c_str());
  }
}

bool has(const YAML::Node & node, const char * key)
{
  return node.IsMap() && node[key].IsDefined();
}

std::optional<double> opt_double_ms(const YAML::Node & node, const char * key)
{
  if (!has(node, key)) return std::nullopt;
  const YAML::Node value = node[key];
  if (value.IsNull()) return std::nullopt;
  return value.as<double>();
}

}  // namespace

int main()
{
  const std::string path = std::string(M00_REPOSITORY_ROOT) + "/configs/predictive_roi.review.yaml";

  YAML::Node root;
  try
  {
    root = YAML::LoadFile(path);
  }
  catch (const std::exception & error)
  {
    std::fprintf(stderr, "FAIL cannot load %s: %s\n", path.c_str(), error.what());
    return 2;
  }
  std::printf("loaded: %s\n", path.c_str());

  // --- 1. 顶层节点必须与 PipelineConfig 的解析域一致 ---
  const std::vector<std::string> expected_top = {
    "pipeline",       "initialization", "control",        "geometry",
    "localization",   "frame_policy",   "time_calibration", "association",
    "predictive_roi", "uncertainty_roi", "input_schedule", "measurement_noise",
    "local_keypoint_model", "dataset_session", "roi_samples"};
  for (const auto & key : expected_top)
  {
    check(root[key].IsDefined(), "review yaml must define top-level node: " + key);
  }

  // --- 2. pipeline.profile / revision ---
  const YAML::Node pipeline = root["pipeline"];
  check(pipeline["profile"].IsDefined(), "pipeline.profile must be defined");
  check(pipeline["revision"].IsDefined(), "pipeline.revision must be defined");
  const std::string profile = pipeline["profile"].as<std::string>();
  check(
    profile == "corrected_baseline",
    "review yaml must select corrected_baseline (not upstream) while exploring ROI");

  // --- 3. predictive_roi 字段与 RoiConfig 一一对应 ---
  const YAML::Node roi = root["predictive_roi"];
  const std::vector<std::string> roi_fields = {
    "enabled",          "max_prior_age_ms",   "max_prediction_dt_ms",
    "recover_after_miss_ms", "global_search_interval_ms", "padding_ratio",
    "min_padding_px",   "min_crop_width",     "min_crop_height",
    "max_crop_area_ratio", "min_camera_depth_m", "miss_expansion_px_per_second",
    "fixed_network_width", "fixed_network_height"};
  for (const auto & field : roi_fields)
  {
    check(has(roi, field.c_str()), "predictive_roi must define: " + field);
  }

  // ROI 默认必须关闭（契约 13）。
  check(roi["enabled"].as<bool>() == false, "predictive_roi.enabled must default to false");

  // G3 固定 640×640（契约 6）。
  check(roi["fixed_network_width"].as<int>() == 640, "fixed_network_width must be 640");
  check(roi["fixed_network_height"].as<int>() == 640, "fixed_network_height must be 640");

  // --- 4. roi_samples 字段与 SampleConfig 一一对应，且四项上限齐备 ---
  const YAML::Node samples = root["roi_samples"];
  for (const char * field :
       {"enabled", "output_directory", "max_total_bytes", "max_events", "max_buffer_bytes",
        "max_buffer_frames", "min_event_interval_ms", "pre_event_duration_ms",
        "post_event_duration_ms", "low_confidence_threshold"})
  {
    check(samples[field].IsDefined(), std::string("roi_samples must define: ") + field);
  }
  check(samples["enabled"].as<bool>() == false, "roi_samples.enabled must default to false");
  check(samples["max_total_bytes"].as<unsigned long long>() > 0, "max_total_bytes must be > 0");
  check(samples["max_events"].as<unsigned long long>() > 0, "max_events must be > 0");
  check(samples["max_buffer_bytes"].as<unsigned long long>() > 0, "max_buffer_bytes must be > 0");
  check(samples["max_buffer_frames"].as<unsigned long long>() > 0, "max_buffer_frames must be > 0");

  // --- 5. G4 能力默认必须关闭（契约 13） ---
  check(
    root["uncertainty_roi"]["enabled"].as<bool>() == false,
    "uncertainty_roi.enabled must default to false");
  check(
    root["input_schedule"]["enabled"].as<bool>() == false,
    "input_schedule.enabled must default to false");
  check(
    root["measurement_noise"]["calibrated_noise_enabled"].as<bool>() == false,
    "calibrated_noise_enabled must default to false");
  check(
    root["local_keypoint_model"]["enabled"].as<bool>() == false,
    "local_keypoint_model.enabled must default to false");
  check(
    root["input_schedule"]["variants"].size() == 0,
    "input_schedule.variants must be empty (no verified compatible assets)");
  check(
    root["measurement_noise"]["assets"].size() == 0,
    "measurement_noise.assets must be empty (no calibration data)");

  // --- 6. 未知资产必须保持 null，不得填猜测值 ---
  check(
    root["geometry"]["catalog_revision"].IsNull(),
    "geometry.catalog_revision must stay null while new-screen geometry is unknown");
  check(
    root["geometry"]["definitions"].size() == 0,
    "geometry.definitions must be empty (unknown new screen)");
  check(
    root["time_calibration"]["camera_receive_minus_exposure_ms"].IsNull(),
    "camera_receive_minus_exposure_ms must stay null without evidence");
  check(
    root["initialization"]["model_rules"].size() == 0,
    "initialization.model_rules must be empty (unknown armor count/radius/P0)");
  check(
    root["association"]["max_reprojection_error_px"].IsNull(),
    "max_reprojection_error_px must stay null until a verifiable threshold exists");

  // --- 7. 该文件自身必须继续声明非法组合约束（防止有人删掉注释就启用） ---
  // 用文本性检查：确认文件仍包含「启动验证应拒绝」的说明。
  {
    std::FILE * file = std::fopen(path.c_str(), "rb");
    check(file != nullptr, "review yaml must be readable as text for the guard-comment check");
    if (file)
    {
      std::string content;
      char buffer[4096];
      std::size_t got = 0;
      while ((got = std::fread(buffer, 1, sizeof(buffer), file)) > 0) content.append(buffer, got);
      std::fclose(file);
      check(
        content.find("upstream_reference + predictive_roi.enabled=true") != std::string::npos,
        "review yaml must keep the illegal-combination guard comment");
    }
  }

  // --- 8. frame_policy 的时间策略必须存在且为保守值 ---
  const YAML::Node frame_policy = root["frame_policy"];
  check(frame_policy["observation_time_policy"].IsDefined(), "observation_time_policy must exist");
  check(frame_policy["crop_time_policy"].IsDefined(), "crop_time_policy must exist");
  check(
    frame_policy["observation_time_policy"].as<std::string>() == "require_verified",
    "observation_time_policy must be require_verified by default");
  check(
    frame_policy["crop_time_policy"].as<std::string>() == "require_verified",
    "crop_time_policy must be require_verified by default");

  // --- 9. NIS 上分位概率应按 4 维给出（约 0.95 -> 9.488） ---
  const auto nis = opt_double_ms(root["association"], "nis_upper_probability");
  check(nis.has_value(), "association.nis_upper_probability must be specified");
  if (nis.has_value())
  {
    check(*nis > 0.9 && *nis < 1.0, "nis_upper_probability must be a probability near 0.95");
  }

  std::printf("m00_yaml_schema_probe: %d checks, %d failures\n", g_checks, g_failures);
  return g_failures == 0 ? 0 : 1;
}
