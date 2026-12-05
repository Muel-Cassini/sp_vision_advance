#ifndef AUTO_AIM__TARGET_HPP
#define AUTO_AIM__TARGET_HPP

#include <Eigen/Dense>
#include <chrono>
#include <optional>
#include <queue>
#include <string>
#include <vector>

#include "armor.hpp"
#include "tools/extended_kalman_filter.hpp"
#include "core/estimate.hpp"
#include "observation/association.hpp"
#include "observation/initialization.hpp"

namespace auto_aim
{

// [M01] 测试接缝：仅本 struct 可见私有提交方法。
// 它不是公共 API，不改变任何成员可见性，也不参与生产代码路径；
// 生产代码无法构造真正的事务对象，故不会误用。
// 由 M00 在 interface.patch 中审查后决定是否保留。
struct TargetTransactionProbe;

class Target
{
public:
  ArmorName name = ArmorName::not_armor;
  ArmorType armor_type = ArmorType::small;
  ArmorPriority priority = ArmorPriority::fifth;
  bool jumped = false;
  int last_id = 0;  // debug only

  Target() = default;
  Target(
    const Armor & armor, std::chrono::steady_clock::time_point t, double radius, int armor_num,
    Eigen::VectorXd P0_dig);
  Target(double x, double vyaw, double radius, double h);

  void predict(std::chrono::steady_clock::time_point t);
  void predict(double dt);
  void update(const Armor & armor);

  Eigen::VectorXd ekf_x() const;
  const tools::ExtendedKalmanFilter & ekf() const;
  std::vector<Eigen::Vector4d> armor_xyza_list() const;

  // V2/G0：原状态导出固定维值快照；不依赖历史 isinit，也不携带诊断容器。
  core::EstimateResult kinematic_snapshot() const;
  // Movement only, also available for legacy Tracker targets. Grants no ROI,
  // geometry, frame, time or corrected initialization qualification.
  std::optional<core::KinematicState> motion_state() const;
  int armor_count() const;

  core::CommitCursor commit_cursor() const;

  bool diverged() const;

  bool convergened();

  bool isinit = false;

  bool checkinit();

private:
  friend class Tracker;
  friend struct TargetTransactionProbe;  // [M01] 测试接缝，见上方说明
  // corrected 正式写入仅允许 Tracker 调用下列互斥事务之一；原 U 接口不改。
  // 写状态与账本原子完成。相同帧第二次提交拒绝；初始化不再融合一次同源观测。
  core::CommitReceipt commit_initial_estimate(const observation::InitializationCandidate & candidate);
  // 内部唯一一次调用 apply_accepted_observations，无第二次运动预测。
  core::CommitReceipt commit_associated_frame(
    const core::FrameCommitContext & transaction, const core::EstimateSnapshot & predicted_prior,
    const observation::AcceptedObservationBatch & observations);
  core::CommitReceipt commit_prediction(
    const core::FrameCommitContext & transaction, const core::EstimateSnapshot & prediction);
  core::CommitReceipt reset_corrected_estimate(const core::FrameCommitContext & transaction);
  // 仅声明数据：实施 G0 时在真实构造/重置路径维护，不自动复用旧 isinit。
  core::Initialization initialization_ = core::Initialization::uninitialized;
  std::optional<core::ModelDescriptor> corrected_model_;
  // 快照来源帧/代次/revision/真实观测时间/标定从此导出，不从当前配置猜。
  core::CommitLedger corrected_ledger_;
  int armor_num_ = 0;
  int switch_count_ = 0;
  int update_count_ = 0;

  bool convergence_ready() const;
  bool is_switch_ = false, is_converged_ = false;

  tools::ExtendedKalmanFilter ekf_;
  std::chrono::steady_clock::time_point t_;

  void update_ypda(const Armor & armor, int id);  // yaw pitch distance angle

  Eigen::Vector3d h_armor_xyz(const Eigen::VectorXd & x, int id) const;
  Eigen::MatrixXd h_jacobian(const Eigen::VectorXd & x, int id) const;
};

}  // namespace auto_aim

#endif  // AUTO_AIM__TARGET_HPP
