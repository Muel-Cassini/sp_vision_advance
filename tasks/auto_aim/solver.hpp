#ifndef AUTO_AIM__SOLVER_HPP
#define AUTO_AIM__SOLVER_HPP

#include <Eigen/Dense>  // 必须在opencv2/core/eigen.hpp上面
#include <Eigen/Geometry>
#include <opencv2/core/eigen.hpp>

#include "armor.hpp"
#include "roi/types.hpp"
#include "observation/types.hpp"

namespace auto_aim
{
class Solver
{
public:
  explicit Solver(const std::string & config_path);

  Eigen::Matrix3d R_gimbal2world() const;

  void set_R_gimbal2world(const Eigen::Quaterniond & q);

  void solve(Armor & armor) const;
  void apply_checked_pose(Armor &, const observation::PoseHypothesis &, const core::FrameContext &) const;

  // V3/G0-G2：先 resolve_geometry，再检查 PnP/深度/重投影，多解留到整帧关联。
  // 未知点阵屏不套旧尺寸/倾角；无对应关系则保留检测并拒绝位姿，不调用求解器。
  // 用 frame.pose 和当前标定，不从正式 Solver 可变全局姿态猜对应时刻。
  // 返回拒绝原因；不就地把失败观测写成有效 Armor 位姿。
  observation::PoseSolveResult solve_observations_checked(
    const observation::ObservationBatch & batch, const core::GeometryContext & geometry) const;

  std::vector<cv::Point2f> reproject_armor(
    const Eigen::Vector3d & xyz_in_world, double yaw, ArmorType type, ArmorName name) const;

  // 仅抽取当前 BIG/SMALL_ARMOR_POINTS/倾角作为 legacy_reference，未知类型返回空。
  // 不确认新赛季尺寸；生成的资产仍须匹配旧模型/点序才能用于兼容性实验。
  std::optional<roi::ArmorGeometry> legacy_reference_geometry(ArmorType type, ArmorName name) const;

  // 显式使用本帧姿态和本 Solver 标定；不改 R_gimbal2world_。
  // 只投影已核实的 ROI 支撑点，逐点检查 camera z > min_depth_m；非法返回 nullopt。
  // 不要求支撑点等于 PnP 特征；二者必须共享刚体坐标系和几何版本。
  // 复用现有变换，不重复做像素旋转补偿，不宣称完整自车平移补偿。
  std::optional<roi::ProjectedArmor> reproject_armor_checked(
    const roi::ArmorPose & armor, const roi::ArmorGeometry & geometry,
    const roi::FrameContext & frame, double min_depth_m) const;

  double oupost_reprojection_error(Armor armor, const double & picth);

  std::vector<cv::Point2f> world2pixel(const std::vector<cv::Point3f> & worldPoints);

private:
  cv::Mat camera_matrix_;
  cv::Mat distort_coeffs_;
  Eigen::Matrix3d R_gimbal2imubody_;
  Eigen::Matrix3d R_camera2gimbal_;
  Eigen::Vector3d t_camera2gimbal_;
  Eigen::Matrix3d R_gimbal2world_;

  void optimize_yaw(Armor & armor) const;

  double armor_reprojection_error(const Armor & armor, double yaw, const double & inclined) const;
  double SJTU_cost(
    const std::vector<cv::Point2f> & cv_refs, const std::vector<cv::Point2f> & cv_pts,
    const double & inclined) const;
};

}  // namespace auto_aim

#endif  // AUTO_AIM__SOLVER_HPP
