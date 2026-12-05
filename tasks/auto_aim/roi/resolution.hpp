#ifndef AUTO_AIM__ROI__RESOLUTION_HPP
#define AUTO_AIM__ROI__RESOLUTION_HPP
#include "network.hpp"

namespace auto_aim::roi
{
struct ModelVariantAsset
{
  std::string variant_key, model_path, semantic_weights_key, output_layout_key;
  core::ObservationDefinition definition;
  ImageSize input_size;
  // Existing v5/v11 four-point adapter IDs. Alternative mappings require a
  // separately implemented decoder; equal tensor shape does not authorize them.
  std::array<core::GeometryPointId, 4> physical_point_ids{0, 1, 2, 3};
};
struct PreparedVariant
{
  ModelVariantAsset asset;
  std::vector<std::int64_t> actual_input_shape;
  std::vector<std::vector<std::int64_t>> actual_output_shapes;
  bool compiled = false, warmed_up = false, decoder_verified = false;
  std::optional<Seconds> compilation_time, warmup_time;
};
struct ResolutionConfig
{
  bool enabled = false;
  std::vector<ModelVariantAsset> variants;
  std::string full_search_variant_key;
  std::optional<double> minimum_feature_span_network_px, switch_hysteresis_ratio;
  std::optional<Seconds> minimum_hold_time;
  std::optional<Seconds> maximum_quality_age;
};
struct ResolutionState
{
  std::string active_variant_key;
  std::optional<TimePoint> last_switch_time;
  std::uint64_t target_generation = 0;
  // 记录该档位是在哪条流上选的。换流后旧档位/滞回必须作废；
  // 0 表示没有历史身份，不允许保持或滞回。
  std::uint64_t stream_epoch = 0;
};
struct ResolutionEvidence
{
  FrameKey key;
  TimePoint observation_time{};
  std::uint64_t target_generation = 0;
  std::optional<double> minimum_feature_span_original_px, localization_error_original_px;
  std::string quality_evidence_key;
};
struct ProjectedFeatureScale
{
  FrameKey key;
  std::uint64_t target_generation = 0;
  std::optional<double> minimum_span_original_px;
  std::string keypoint_definition_key;
};
struct ResolutionDecision
{
  FrameKey key;
  RoiBoundsResult bounds;
  std::string variant_key;
  ImageSize network_size;
  Reason reason = Reason::none;
};
class PreparedModelPool
{
public:
  PreparedModelPool();
  ~PreparedModelPool();
  PreparedModelPool(const PreparedModelPool &) = delete;
  PreparedModelPool & operator=(const PreparedModelPool &) = delete;
  // 仅初始化阶段加载/编译/预热。校验真实张量和分支解码，缺兼容模型不得启用。
  std::vector<PreparedVariant> prepare(const std::vector<ModelVariantAsset> & assets);
  // 逐帧只选已准备实例，禁止reshape/compile；结果携带自身帧键和物点语义。
  NetworkDetections infer_and_decode(const std::string & variant_key, const PreparedNetworkInput & input);
private:
  struct State;
  std::unique_ptr<State> state_;
};
// G4联合选择ROI/实际张量档位。ROI扩张后重新核对特征像素，滞回与保持时间按真实时刻。
// 不凭插值宣称恢复原图细节；不使用未来未取得的本帧检测质量决定本帧输入。
ProjectedFeatureScale estimate_projected_feature_scale(
  const core::EstimateSnapshot & estimate, const Solver & solver, const FrameContext & frame);
ResolutionDecision choose_roi_and_input(
  const FrameContext & frame, const RoiBoundsResult & bounds,
  const ProjectedFeatureScale & projected_scale,
  const ResolutionEvidence & previous_quality, const ResolutionState & state,
  const std::vector<PreparedVariant> & prepared, const ResolutionConfig & config);
std::vector<ConfigIssue> validate_resolution_assets(
  const ResolutionConfig & config, const std::vector<PreparedVariant> & prepared);
}  // namespace auto_aim::roi
#endif
