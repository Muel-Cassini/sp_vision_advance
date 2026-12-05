#ifndef AUTO_AIM__ROI__CONFIG_HPP
#define AUTO_AIM__ROI__CONFIG_HPP

#include "types.hpp"

namespace auto_aim::roi
{
struct RoiConfig
{
  bool enabled = false;
  // enabled 时必须提供并验证；不把未标定的阈值默认为实车安全参数。
  std::optional<Seconds> max_prior_age;
  std::optional<Seconds> max_prediction_dt;
  std::optional<Seconds> recover_after_miss;
  std::optional<Seconds> global_search_interval;
  std::optional<double> padding_ratio;
  std::optional<int> min_padding_px;
  std::optional<ImageSize> min_crop_size;
  std::optional<double> max_crop_area_ratio;
  std::optional<double> min_camera_depth_m;
  std::optional<double> miss_expansion_px_per_second;
  // 第一阶段实际网络仍固定 640×640；该字段仅描述已核实的后端能力。
  ImageSize fixed_network_size{640, 640};
};

struct SampleConfig
{
  bool enabled = false;
  std::string output_directory;
  std::uint64_t max_total_bytes = 0;
  std::uint64_t max_events = 0;
  std::uint64_t max_buffer_bytes = 0, max_buffer_frames = 0;
  std::optional<Seconds> min_event_interval;
  std::optional<Seconds> pre_event_duration;
  std::optional<Seconds> post_event_duration;
  // 低置信度只是采样触发条件，不作为定位协方差或真值。
  std::optional<double> low_confidence_threshold;
};

struct ConfigIssue
{
  std::string field;
  std::string message;
};

// 读取 predictive_roi 节点；时间策略/关联策略独立于该开关，见 PipelineConfig。
RoiConfig load_config(const std::string & config_path);
// 验证必填值、范围、持续时间与固定输入尺寸；失败应在启动时明确报错。
std::vector<ConfigIssue> validate_config(const RoiConfig & config);
// 验证磁盘/事件/内存字节/帧数全部有上限；禁用不创建目录或写盘线程。
std::vector<ConfigIssue> validate_sample_config(const SampleConfig & config);
}  // namespace auto_aim::roi

#endif
