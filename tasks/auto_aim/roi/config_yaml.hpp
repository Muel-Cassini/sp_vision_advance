#ifndef AUTO_AIM__ROI__CONFIG_YAML_HPP
#define AUTO_AIM__ROI__CONFIG_YAML_HPP

// M00 内部配置读取工具。
//
// 仅由 tasks/auto_aim/roi/config.cpp 与 tasks/auto_aim/runtime/configuration.cpp
// 使用，不是其他模块的公共接口，不要在新模块里 include 本文件。
// 这样配置解析只有一份实现，又不必把 yaml-cpp 泄漏到框架公共头文件里。
//
// 设计约束（见 CONTRACT_DECISIONS D-7b）：
//   - 缺失的 optional 字段保持 std::nullopt，绝不用"看起来保守"的默认值补上；
//   - 重复键、类型错误、非有限值一律记为 ConfigIssue / 抛出，不静默忽略；
//   - 时间字段在 YAML 中以 *_ms 表达，读完立即换算成 core::Seconds。

#include <yaml-cpp/yaml.h>

#include <cmath>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "config.hpp"
#include "pipeline.hpp"

namespace auto_aim::roi::config_yaml
{

// 解析期诊断收集器：解析失败不是致命异常，交给 validate_* 统一裁决。
struct Diag
{
  std::vector<ConfigIssue> issues;
  void add(std::string field, std::string message);
  bool empty() const { return issues.empty(); }
};

// --- 标量读取：缺失返回 nullopt，类型错误记 issue 后返回 nullopt ---
std::optional<double> read_double(const YAML::Node & node, const char * key, Diag & diag,
                                 const std::string & path);
std::optional<double> read_seconds_ms(const YAML::Node & node, const char * key, Diag & diag,
                                      const std::string & path);
// 同上，但直接给出已换算的 core::Seconds，供 optional<Seconds> 字段使用。
std::optional<core::Seconds> read_duration_ms(const YAML::Node & node, const char * key,
                                              Diag & diag, const std::string & path);
std::optional<int> read_int(const YAML::Node & node, const char * key, Diag & diag,
                            const std::string & path);
std::optional<std::uint64_t> read_u64(const YAML::Node & node, const char * key, Diag & diag,
                                      const std::string & path);
bool read_bool(const YAML::Node & node, const char * key, bool fallback, Diag & diag,
               const std::string & path);
std::string read_string(const YAML::Node & node, const char * key, std::string fallback,
                        Diag & diag, const std::string & path);

// 明确区分"显式写 null"与"根本没写"：两者都得到 nullopt，但后者可用于要求必填。
bool present(const YAML::Node & node, const char * key);

// 递归检查重复键。yaml-cpp 会把重复键保留为多个节点，必须显式发现，
// 否则 operator[] 取到哪一个取决于实现，配置含义不确定。
void collect_duplicate_keys(const YAML::Node & node, const std::string & path, Diag & diag);

// --- 三个配置段的解析入口（实现在 config.cpp，供两个翻译单元共用） ---
RoiConfig parse_roi_config(const YAML::Node & node, Diag & diag);
SampleConfig parse_sample_config(const YAML::Node & node, Diag & diag);
PipelineConfig parse_pipeline_config(const YAML::Node & root, Diag & diag);

// 解析整个文件并检查顶层结构；失败抛 std::runtime_error。
YAML::Node load_yaml_root(const std::string & config_path);

}  // namespace auto_aim::roi::config_yaml

#endif  // AUTO_AIM__ROI__CONFIG_YAML_HPP
