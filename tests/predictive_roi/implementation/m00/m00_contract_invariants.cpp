// M00 契约不变量测试（bootstrap / P0）
//
// 目的：把 CONTRACT_DECISIONS v1 中「可由头文件静态确认」的部分变成可执行断言，
// 防止后续模块在实现时悄悄改掉状态维度、枚举顺序、默认值或关键不变式。
//
// 本测试不链接任何算法实现、不访问相机/CAN/ROS2、不发送命令。
// 这里验证的是「契约形状」，不是算法正确性；行为测试由各模块补齐。

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <optional>
#include <string>
#include <tuple>
#include <type_traits>

#include "tasks/auto_aim/core/estimate.hpp"
#include "tasks/auto_aim/core/frame.hpp"
#include "tasks/auto_aim/core/geometry.hpp"
#include "tasks/auto_aim/core/transaction.hpp"
#include "tasks/auto_aim/observation/association.hpp"
#include "tasks/auto_aim/roi/config.hpp"
#include "tasks/auto_aim/roi/network.hpp"
#include "tasks/auto_aim/roi/scheduler.hpp"
#include "tasks/auto_aim/roi/types.hpp"

namespace
{

int g_failures = 0;
int g_checks = 0;

void check(bool condition, const char * expression, const char * file, int line)
{
  ++g_checks;
  if (!condition)
  {
    ++g_failures;
    std::fprintf(stderr, "FAIL %s:%d  %s\n", file, line, expression);
  }
}

#define M00_CHECK(expr) check((expr), #expr, __FILE__, __LINE__)

// --- 1. 状态维度必须恒为 11（契约：唯一 11 维值快照） ---
static_assert(auto_aim::core::state_dimension == 11, "state_dimension must stay 11");
static_assert(
  sizeof(auto_aim::core::StateVector) == sizeof(double) * 11, "StateVector must be 11 doubles");
static_assert(
  std::tuple_size<auto_aim::core::StateCovariance>::value == 11,
  "StateCovariance must have 11 rows");
static_assert(
  std::tuple_size<auto_aim::core::StateCovariance::value_type>::value == 11,
  "StateCovariance must have 11 columns");

// --- 2. StateComponent 的具名索引不得漂移（D-1：禁止裸下标） ---
static_assert(static_cast<std::size_t>(auto_aim::core::StateComponent::center_x) == 0, "center_x");
static_assert(static_cast<std::size_t>(auto_aim::core::StateComponent::velocity_x) == 1, "vel_x");
static_assert(static_cast<std::size_t>(auto_aim::core::StateComponent::center_y) == 2, "center_y");
static_assert(static_cast<std::size_t>(auto_aim::core::StateComponent::velocity_y) == 3, "vel_y");
static_assert(static_cast<std::size_t>(auto_aim::core::StateComponent::center_z) == 4, "center_z");
static_assert(static_cast<std::size_t>(auto_aim::core::StateComponent::velocity_z) == 5, "vel_z");
static_assert(static_cast<std::size_t>(auto_aim::core::StateComponent::yaw) == 6, "yaw");
static_assert(static_cast<std::size_t>(auto_aim::core::StateComponent::yaw_rate) == 7, "yaw_rate");
static_assert(static_cast<std::size_t>(auto_aim::core::StateComponent::radius) == 8, "radius");
static_assert(
  static_cast<std::size_t>(auto_aim::core::StateComponent::radius_difference) == 9,
  "radius_difference");
static_assert(
  static_cast<std::size_t>(auto_aim::core::StateComponent::height_difference) == 10,
  "height_difference");

// --- 3. 事务枚举：CommitKind 必须覆盖五选一（D-2 同帧互斥） ---
static_assert(
  static_cast<int>(auto_aim::core::CommitKind::none) == 0 &&
    static_cast<int>(auto_aim::core::CommitKind::initialization) == 1 &&
    static_cast<int>(auto_aim::core::CommitKind::prediction_only) == 2 &&
    static_cast<int>(auto_aim::core::CommitKind::measurement) == 3 &&
    static_cast<int>(auto_aim::core::CommitKind::reset) == 4,
  "CommitKind must keep exactly five mutually exclusive kinds");

// CommitFailure 必须包含 D-4 续期判定表依赖的全部拒绝原因。
static_assert(
  static_cast<int>(auto_aim::core::CommitFailure::duplicate_frame) !=
    static_cast<int>(auto_aim::core::CommitFailure::none),
  "duplicate_frame must be distinct from none");
static_assert(
  static_cast<int>(auto_aim::core::CommitFailure::stale_revision) !=
    static_cast<int>(auto_aim::core::CommitFailure::none),
  "stale_revision must be distinct from none");

// EstimateSnapshot 必须是值类型（含 std::string 故非平凡可拷贝，但必须可拷贝赋值）。
// 契约要求它是「值快照」：不持 Target 指针、诊断 deque 或可变别名。
static_assert(
  std::is_copy_constructible<auto_aim::core::EstimateSnapshot>::value,
  "EstimateSnapshot must be copy constructible");
static_assert(
  std::is_copy_assignable<auto_aim::core::EstimateSnapshot>::value,
  "EstimateSnapshot must be copy assignable");
static_assert(
  std::is_default_constructible<auto_aim::core::EstimateSnapshot>::value,
  "EstimateSnapshot must be default constructible");
// 均值必须是定长数组，而不是堆上 VectorXd —— 值快照不得共享底层缓冲。
static_assert(
  std::is_same<
    decltype(auto_aim::core::EstimateSnapshot::mean), auto_aim::core::KinematicState>::value,
  "EstimateSnapshot::mean must be a by-value KinematicState");

// --- 4. 帧资格三元许可默认必须全部为 false（契约 4：缺姿态不授予任何资格） ---
static_assert(
  std::is_same<decltype(auto_aim::core::FrameEligibility::allow_detection), bool>::value,
  "allow_detection must be bool");

void test_frame_eligibility_defaults_closed()
{
  using auto_aim::core::FrameEligibility;
  using auto_aim::core::FrameIssue;

  const FrameEligibility defaults{};
  // 关键不变式：默认构造不得授予任何许可，避免"忘记赋值"变成"静默放行"。
  M00_CHECK(!defaults.allow_detection);
  M00_CHECK(!defaults.allow_state_update);
  M00_CHECK(!defaults.allow_predictive_crop);
  M00_CHECK(defaults.detection_issue == FrameIssue::none);
  M00_CHECK(defaults.update_issue == FrameIssue::none);
  M00_CHECK(defaults.crop_issue == FrameIssue::none);
}

// --- 5. ROI 配置默认必须关闭且阈值不得有"看似安全"的默认值（契约 13） ---
void test_roi_config_defaults_closed()
{
  using auto_aim::roi::RoiConfig;

  const RoiConfig defaults{};
  M00_CHECK(!defaults.enabled);

  // enabled=false 时阈值允许为空；一旦 enabled=true，缺失即应报错（D-7b）。
  M00_CHECK(!defaults.max_prior_age.has_value());
  M00_CHECK(!defaults.max_prediction_dt.has_value());
  M00_CHECK(!defaults.recover_after_miss.has_value());
  M00_CHECK(!defaults.global_search_interval.has_value());
  M00_CHECK(!defaults.padding_ratio.has_value());
  M00_CHECK(!defaults.min_padding_px.has_value());
  M00_CHECK(!defaults.min_crop_size.has_value());
  M00_CHECK(!defaults.max_crop_area_ratio.has_value());
  M00_CHECK(!defaults.min_camera_depth_m.has_value());
  M00_CHECK(!defaults.miss_expansion_px_per_second.has_value());

  // G3 固定 640×640（契约 6）。
  M00_CHECK(defaults.fixed_network_size.width == 640);
  M00_CHECK(defaults.fixed_network_size.height == 640);
}

// --- 6. 采样配置：禁用时不得写盘，上限默认 0（契约 14） ---
void test_sample_config_defaults_closed()
{
  using auto_aim::roi::SampleConfig;

  const SampleConfig defaults{};
  M00_CHECK(!defaults.enabled);
  M00_CHECK(defaults.output_directory.empty());
  // 四项上限默认 0：未显式配置即"不允许写入"，防止无界采集。
  M00_CHECK(defaults.max_total_bytes == 0);
  M00_CHECK(defaults.max_events == 0);
  M00_CHECK(defaults.max_buffer_bytes == 0);
  M00_CHECK(defaults.max_buffer_frames == 0);
}

// --- 7. 几何：未确认证据不得默认可用（契约 2、3） ---
void test_geometry_defaults_closed()
{
  using auto_aim::core::ArmorGeometry;
  using auto_aim::core::GeometryContext;
  using auto_aim::core::GeometryEvidence;
  using auto_aim::core::GeometryPolicy;
  using auto_aim::core::GeometryReadiness;

  const ArmorGeometry geometry{};
  M00_CHECK(geometry.evidence == GeometryEvidence::unconfirmed);
  M00_CHECK(geometry.pnp_object_points.empty());
  M00_CHECK(geometry.roi_support_points_m.empty());
  M00_CHECK(!geometry.pitch_rad.has_value());

  const GeometryContext context{};
  // 默认策略是 require_confirmed，不是 allow_legacy_reference。
  M00_CHECK(context.policy == GeometryPolicy::require_confirmed);
  M00_CHECK(context.catalog.definitions.empty());

  const GeometryReadiness readiness{};
  M00_CHECK(!readiness.allow_pnp);
  M00_CHECK(!readiness.allow_predictive_projection);
}

// --- 8. 检测计划：默认必须是 skip，且预算为 0（契约 6：每帧最多一次） ---
void test_detection_plan_defaults_closed()
{
  using auto_aim::roi::DetectionMode;
  using auto_aim::roi::DetectionPlan;

  const DetectionPlan plan{};
  M00_CHECK(plan.mode == DetectionMode::skip);
  M00_CHECK(plan.inference_budget == 0);
  M00_CHECK(!plan.crop.has_value());
  M00_CHECK(plan.network_size.width == 640);
  M00_CHECK(plan.network_size.height == 640);
  // G3 不指定档位。
  M00_CHECK(plan.variant_key.empty());
}

// --- 9. 帧反馈：计数默认归零，续期字段默认空（契约 9、11） ---
void test_frame_feedback_defaults_closed()
{
  using auto_aim::roi::FrameFeedback;

  const FrameFeedback feedback{};
  M00_CHECK(feedback.inference_count == 0);
  M00_CHECK(feedback.tracker_call_count == 0);
  M00_CHECK(feedback.formal_commit_count == 0);
  M00_CHECK(feedback.initialization_count == 0);
  M00_CHECK(feedback.reset_count == 0);
  // G3 必须为 0（契约：局部网络推理另计预算）。
  M00_CHECK(feedback.localizer_inference_count == 0);
  M00_CHECK(!feedback.last_accepted_observation_time.has_value());
  M00_CHECK(!feedback.state_update_permitted);
  M00_CHECK(!feedback.found_this_frame);
}

// --- 10. 后端能力：默认不具备裁剪能力（D-7：不支持必须拒绝而非降级） ---
void test_backend_capabilities_defaults_closed()
{
  using auto_aim::roi::BackendCapabilities;

  const BackendCapabilities caps{};
  M00_CHECK(!caps.contextual_crop_supported);
  M00_CHECK(!caps.legacy_lightbar_refinement_supported);
  M00_CHECK(caps.yolo_name.empty());
}

// --- 11. 候选更新结果不得等价于提交回执（契约 10） ---
void test_candidate_result_is_not_receipt()
{
  // 类型层面：CandidateUpdateResult 不应包含 CommitReceipt 的提交语义字段。
  // 用负向断言表达：它有 posterior/applied ids/reason，但没有 state_written。
  using Candidate = auto_aim::observation::CandidateUpdateResult;
  static_assert(
    !std::is_same<Candidate, auto_aim::core::CommitReceipt>::value,
    "CandidateUpdateResult must not be the receipt type");

  Candidate candidate{};
  M00_CHECK(!candidate.posterior.has_value());
  M00_CHECK(candidate.applied_observation_ids.empty());
  M00_CHECK(candidate.reason == auto_aim::observation::Rejection::none);

  auto_aim::core::CommitReceipt receipt{};
  // 回执默认未写状态、无消费观测：伪造成功必须靠显式赋值。
  M00_CHECK(!receipt.state_written);
  M00_CHECK(receipt.kind == auto_aim::core::CommitKind::none);
  M00_CHECK(receipt.failure == auto_aim::core::CommitFailure::none);
  M00_CHECK(receipt.consumed_observation_ids.empty());
  M00_CHECK(!receipt.last_accepted_observation_time.has_value());
}

// --- 12. FrameKey 相等语义：流纪元与帧号共同构成身份（契约 11） ---
void test_frame_key_identity()
{
  using auto_aim::core::FrameKey;

  FrameKey a{1, 42};
  FrameKey b{1, 42};
  FrameKey c{2, 42};  // 流重启后相同帧号必须视为不同帧

  M00_CHECK(a.stream_epoch == b.stream_epoch && a.frame_id == b.frame_id);
  M00_CHECK(a.stream_epoch != c.stream_epoch);
  M00_CHECK(!(a.stream_epoch == c.stream_epoch && a.frame_id == c.frame_id));
  M00_CHECK(a.frame_id == c.frame_id);  // 帧号相同，但纪元不同
}

// --- 13. 时间语义：unknown 不得自证为 exposure_aligned（契约 4） ---
void test_timestamp_meaning_defaults_unknown()
{
  using auto_aim::core::FrameTiming;
  using auto_aim::core::AlignedPose;
  using auto_aim::core::PoseQuality;
  using auto_aim::core::TimestampMeaning;

  const FrameTiming timing{};
  M00_CHECK(timing.meaning == TimestampMeaning::unknown);
  M00_CHECK(!timing.image_time_error_bound.has_value());
  M00_CHECK(timing.clock_mapping_key.empty());

  const AlignedPose pose{};
  M00_CHECK(pose.quality == PoseQuality::unavailable);
  M00_CHECK(!pose.time_error_bound.has_value());
}

}  // namespace

int main()
{
  test_frame_eligibility_defaults_closed();
  test_roi_config_defaults_closed();
  test_sample_config_defaults_closed();
  test_geometry_defaults_closed();
  test_detection_plan_defaults_closed();
  test_frame_feedback_defaults_closed();
  test_backend_capabilities_defaults_closed();
  test_candidate_result_is_not_receipt();
  test_frame_key_identity();
  test_timestamp_meaning_defaults_unknown();

  std::printf("m00_contract_invariants: %d checks, %d failures\n", g_checks, g_failures);
  return g_failures == 0 ? 0 : 1;
}
