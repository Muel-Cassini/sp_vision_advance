#ifndef AUTO_AIM__TRACKER_HPP
#define AUTO_AIM__TRACKER_HPP

#include <Eigen/Dense>
#include <chrono>
#include <list>
#include <string>

#include "armor.hpp"
#include "solver.hpp"
#include "target.hpp"
#include "roi/snapshot.hpp"
#include "roi/scheduler.hpp"
#include "runtime/tracking_result.hpp"
#include "tasks/omniperception/perceptron.hpp"
#include "tools/thread_safe_queue.hpp"

namespace auto_aim
{
// [M06/M08] 测试接缝：仅测试可见，用于把真实 Target 放进 Tracker 以便
// 在无相机/无模型的环境里验证只读快照路径。生产代码无法构造此类型。
struct TrackerSnapshotProbe;

class Tracker
{
  friend struct TrackerSnapshotProbe;
public:
  Tracker(const std::string & config_path, Solver & solver);

  std::string state() const;

  // U 参考路径的本帧真实观测结果：只有本帧检测确实匹配/初始化了目标才为 true。
  // 旧路径在 temp_lost 会保留 targets，不能用“targets 非空”反推本帧找到目标。
  bool last_frame_found() const { return last_frame_found_; }

  // V3：只读值快照；检查来源标定和几何目录，不把请求的新资产覆写到旧状态。
  core::EstimateResult estimator_snapshot(
    const std::string & calibration_key, const core::GeometryContext & geometry) const;

  // corrected 基线和 ROI 共用：检查资格 → 一次纯预测 → 合法PnP假设 → 联合关联
  // → 更新前创新门控 → 一次正式提交。保留 Decider 业务优先级，不保留薄弱几何关联。
  // armors 的 observation_id 与 evidence 对齐；本帧坏姿态禁止更新，不复用旧姿态。
  // PnP 是唯一测量入口；未知几何不初始化。旧几何失效由正式处理清理/换代次，
  // ROI 查询只能报告失效，不得自行修改 Target；无合法新状态返回空目标给控制分支。
  // 返回本帧结果，不读取上一帧 last_frame_feedback。未知的其他检测不清空合法目标。
  // 不调用整段旧 track/update_target 叠加处理；初始化/更新/纯预测/重置每帧只选一个事务。
  runtime::TrackingFrameResult track_frame(
    std::list<Armor> & armors, const roi::FrameContext & frame,
    const core::FrameEligibility & eligibility, const observation::ImageDetections & evidence,
    const observation::AssociationConfig & config, const core::GeometryContext & geometry,
    const observation::InitializationConfig & initialization,
    const observation::NoiseConfig & noise, const roi::FrameTransform & transform);

  std::list<Target> track(
    std::list<Armor> & armors, std::chrono::steady_clock::time_point t,
    bool use_enemy_color = true);

  std::tuple<omniperception::DetectionResult, std::list<Target>> track(
    const std::vector<omniperception::DetectionResult> & detection_queue, std::list<Armor> & armors,
    std::chrono::steady_clock::time_point t, bool use_enemy_color = true);

private:
  Solver & solver_;
  Color enemy_color_;
  int min_detect_count_;
  int max_temp_lost_count_;
  int detect_count_;
  int temp_lost_count_;
  int outpost_max_temp_lost_count_;
  int normal_temp_lost_count_;
  std::string state_, pre_state_;
  // 最近一次旧路径 track() 是否由本帧真实观测驱动；不由返回的 targets 推断。
  bool last_frame_found_ = false;
  Target target_;
  std::chrono::steady_clock::time_point last_timestamp_;
  ArmorPriority omni_target_priority_;

  // corrected 帧处理去重；正式来源和观测年龄只由 Target 的账本维护。
  std::optional<roi::FrameKey> last_corrected_frame_;
  std::uint64_t next_target_generation_ = 1;

  void state_machine(bool found);

  bool set_target(std::list<Armor> & armors, std::chrono::steady_clock::time_point t);

  bool update_target(std::list<Armor> & armors, std::chrono::steady_clock::time_point t);
};

}  // namespace auto_aim

#endif  // AUTO_AIM__TRACKER_HPP
