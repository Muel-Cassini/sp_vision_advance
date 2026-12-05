// M00 阶段3：离线核心的真实链接与运行验证。
//
// 这个测试存在的理由：证明核心库**真的能链接并运行**，而不只是"头文件编译通过"。
// 框架文档反复强调「头文件可编译 ≠ 可链接调用」。
//
// 分工边界（重要）：
//   本文件只调用**已经交付实现**的符号：
//     - roi::load_config / validate_config   （M00 配置实现，本轮交付）
//     - runtime::load_runtime_config         （M00 运行时配置，本轮交付）
//     - tools::logger()                      （既有实现）
//     - io::Command / io::ShootMode           （本轮头文件切分后离线可用）
//     - Target 的既有公有接口                  （target.cpp 既有实现）
//
//   V4 新声明但**尚无定义**的符号（evaluate_rotation_regime、validate_estimate、
//   KinematicState::yaw_rate_rad_s、Target::commit_cursor 等）属于 M01/M04/M06 的交付范围。
//   按契约禁止为它们提供空实现来"保链接"，因此本文件**不链接它们**；
//   它们的缺口由下面的 missing_symbols 清单显式记录并报告，而不是伪装成通过。
//
// 若已交付符号缺失，本目标链接失败——那才是真正的红灯。

#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

#include "io/command.hpp"
#include "tasks/auto_aim/aimer.hpp"
#include "tasks/auto_aim/core/estimate.hpp"
#include "tasks/auto_aim/core/transaction.hpp"
#include "tasks/auto_aim/roi/config.hpp"
#include "tasks/auto_aim/runtime/frame_processor.hpp"
#include "tasks/auto_aim/solver.hpp"
#include "tasks/auto_aim/target.hpp"
#include "tools/logger.hpp"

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

}  // namespace

int main()
{
  // --- 1. 真实调用 M00 配置实现（符号来自 config.cpp） ---
  {
    auto_aim::roi::RoiConfig roi{};
    roi.enabled = true;
    roi.max_prior_age = auto_aim::core::Seconds{0.08};
    roi.max_prediction_dt = auto_aim::core::Seconds{0.08};
    roi.recover_after_miss = auto_aim::core::Seconds{0.04};
    roi.global_search_interval = auto_aim::core::Seconds{0.25};
    roi.padding_ratio = 1.5;
    roi.min_padding_px = 32;
    roi.min_crop_size = auto_aim::core::ImageSize{64, 64};
    roi.max_crop_area_ratio = 0.85;
    roi.min_camera_depth_m = 0.05;
    roi.miss_expansion_px_per_second = 800.0;

    const auto issues = auto_aim::roi::validate_config(roi);
    check(issues.empty(), "a fully specified RoiConfig must validate (real config.cpp symbol)");

    // 缺一项就必须报错，证明校验逻辑真的被执行。
    auto_aim::roi::RoiConfig broken = roi;
    broken.min_camera_depth_m.reset();
    check(
      !auto_aim::roi::validate_config(broken).empty(),
      "dropping a required threshold must be detected");
  }

  // --- 2. 真实读取审阅配置（符号来自 configuration.cpp） ---
  {
    const std::string path =
      std::string(M00_REPOSITORY_ROOT) + "/configs/predictive_roi.review.yaml";
    auto config = auto_aim::runtime::load_runtime_config(path);
    check(config != nullptr, "load_runtime_config must return a config (real symbol)");
    check(
      config->pipeline.profile == auto_aim::core::ExecutionProfile::corrected_baseline,
      "review yaml profile must decode");
    check(!config->pipeline.roi.enabled, "review yaml keeps ROI disabled");

    auto_aim::roi::BackendCapabilities backend;
    backend.yolo_name="yolov5";backend.contextual_crop_supported=true;backend.network_size={640,640};
    backend.definition={"assets/yolov5.xml","yolov5_four_keypoints_v1"};
    auto issues = auto_aim::runtime::validate_runtime_config(*config, backend);

    // 该审阅配置**故意**把 association.max_reprojection_error_px 留成 null，
    // 并在文件中注明「corrected启动前必须给出可验证的阈值」。
    // 因此 corrected_baseline 缺该阈值时被拒绝是**正确行为**，不是缺陷。
    const bool only_reprojection_gap =
      issues.size() == 1 && issues[0].field == "association.max_reprojection_error_px";
    check(
      only_reprojection_gap,
      "review yaml must be rejected for exactly one reason: the intentionally-null "
      "reprojection threshold (got " +
        std::to_string(issues.size()) + " issue(s))");
    for (const auto & issue : issues)
      std::printf("  review-yaml issue: %s: %s\n", issue.field.c_str(), issue.message.c_str());

    // 补齐该阈值后必须完全通过——证明拒绝确实只因这一个缺口。
    auto patched = auto_aim::runtime::load_runtime_config(path);
    auto mutable_config = *patched;
    mutable_config.pipeline.association.max_reprojection_error_px = 12.0;
    const auto patched_issues = auto_aim::runtime::validate_runtime_config(
      mutable_config, backend);
    check(
      patched_issues.empty(),
      "supplying the reprojection threshold must make the review yaml valid "
      "(got " + std::to_string(patched_issues.size()) + " issue(s))");
  }

  // --- 3. 既有 Target 状态类型真实可用（target.cpp 既有实现） ---
  {
    auto_aim::Target target;
    // 默认构造的 Target 不得自称为已初始化（契约 g0_initialization_snapshot_value）。
    // 注意：Target() = default，name/armor_type 等标量成员并**没有**被初始化，
    // 不能断言其值——这正是 M01 需要在真实构造/重置路径里收口的地方。
    check(!target.isinit, "default Target must be uninitialized");
    // 记录一个真实的待收口事实，供 M01 参考：
    // Target() = default 不初始化 name/armor_type/priority/last_id 等标量成员，
    // 因此这里**不能**对它们做任何值断言。M01 需定义真实的构造/重置语义。
    std::printf(
      "note: Target() = default leaves name/armor_type/priority uninitialized; "
      "M01 must define real construction/reset semantics before they are read.\n");
  }

  // --- 4. 11 维状态容器真实可用（纯头文件契约，无待实现符号） ---
  {
    auto_aim::core::KinematicState state{};
    state.values[static_cast<std::size_t>(auto_aim::core::StateComponent::radius)] = 0.2;
    state.values[static_cast<std::size_t>(auto_aim::core::StateComponent::yaw_rate)] = 1.5;

    // 具名枚举与裸索引必须指向同一槽位（D-1：新代码禁止裸下标）。
    check(
      state.values[static_cast<std::size_t>(auto_aim::core::StateComponent::radius)] == 0.2,
      "radius must live at StateComponent::radius");
    check(
      state.values[static_cast<std::size_t>(auto_aim::core::StateComponent::yaw_rate)] == 1.5,
      "yaw_rate must live at StateComponent::yaw_rate");

    // 值快照必须是可拷贝的独立副本，不共享底层状态。
    auto_aim::core::EstimateSnapshot snapshot{};
    snapshot.mean = state;
    auto_aim::core::EstimateSnapshot copy = snapshot;
    copy.mean.values[static_cast<std::size_t>(auto_aim::core::StateComponent::radius)] = 0.9;
    check(
      snapshot.mean.values[static_cast<std::size_t>(auto_aim::core::StateComponent::radius)] ==
        0.2,
      "EstimateSnapshot copy must not alias the source (value semantics)");
  }

  // --- 5. 未实现符号清单：显式记录，不伪装成已链接 ---
  //
  // 这些符号在头文件中已声明但尚无定义，属 M01/M04/M06 交付范围。
  // 按契约禁止提供空实现保链接，故此处只做存在性报告。
  {
    struct MissingSymbol
    {
      const char * symbol;
      const char * owner;
    };
    const MissingSymbol missing[] = {
      {"auto_aim::evaluate_rotation_regime", "M06（Aimer 具名角速度接缝，D-5）"},
      {"auto_aim::core::validate_estimate", "M01（状态校验）"},
      {"auto_aim::core::propagate_estimate", "M01（纯运动原语）"},
      {"auto_aim::core::KinematicState::yaw_rate_rad_s", "M01（具名读取）"},
      {"auto_aim::core::KinematicState::radius_m", "M01（具名读取）"},
      {"auto_aim::Target::commit_cursor", "M01（事务账本读取）"},
      {"auto_aim::Target::kinematic_snapshot", "M01（值快照导出）"},
      {"auto_aim::roi::prepare_frame", "M06（逐帧只读查询）"},
      {"auto_aim::observation::associate_frame", "M05（整帧关联）"},
    };
    const std::size_t missing_count = sizeof(missing) / sizeof(missing[0]);
    check(missing_count > 0, "missing-symbol inventory must be recorded");

    std::printf("core link scope: %zu declared-but-unimplemented symbol(s) belong to other modules:\n",
                missing_count);
    for (const auto & entry : missing) std::printf("  - %s -> %s\n", entry.symbol, entry.owner);
  }

  // --- 6. 日志后端真实链接（tools::logger 来自 tools/logger.cpp） ---
  {
    auto logger = tools::logger();
    check(logger != nullptr, "tools::logger() must return a real logger from the core lib");
  }

  // --- 7. io::Command / io::ShootMode 已与 CAN 分离（阶段3 头文件修补） ---
  {
    io::Command command{false, false, 0.0, 0.0};
    check(!command.control && !command.shoot, "default Command must be inert");
    // 这个枚举以前在 io/cboard.hpp，会传递 <linux/can.h>；现在必须离线可用。
    io::ShootMode mode = io::both_shoot;
    check(mode == io::both_shoot, "ShootMode must be usable without CAN headers");
    check(io::SHOOT_MODES.size() == 3, "SHOOT_MODES must remain available via command.hpp");
  }

  std::printf("m00_core_link_check: %d checks, %d failures\n", g_checks, g_failures);
  return g_failures == 0 ? 0 : 1;
}
