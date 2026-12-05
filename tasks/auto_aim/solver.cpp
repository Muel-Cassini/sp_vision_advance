#include "solver.hpp"

#include <yaml-cpp/yaml.h>

#include <limits>
#include <vector>

#include "tasks/auto_aim/core/geometry.hpp"
#include "tasks/auto_aim/observation/association.hpp"
#include "tools/logger.hpp"
#include "tools/math_tools.hpp"

namespace auto_aim
{
constexpr double LIGHTBAR_LENGTH = 56e-3;     // m
constexpr double BIG_ARMOR_WIDTH = 230e-3;    // m
constexpr double SMALL_ARMOR_WIDTH = 135e-3;  // m

const std::vector<cv::Point3f> BIG_ARMOR_POINTS{
  {0, BIG_ARMOR_WIDTH / 2, LIGHTBAR_LENGTH / 2},
  {0, -BIG_ARMOR_WIDTH / 2, LIGHTBAR_LENGTH / 2},
  {0, -BIG_ARMOR_WIDTH / 2, -LIGHTBAR_LENGTH / 2},
  {0, BIG_ARMOR_WIDTH / 2, -LIGHTBAR_LENGTH / 2}};
const std::vector<cv::Point3f> SMALL_ARMOR_POINTS{
  {0, SMALL_ARMOR_WIDTH / 2, LIGHTBAR_LENGTH / 2},
  {0, -SMALL_ARMOR_WIDTH / 2, LIGHTBAR_LENGTH / 2},
  {0, -SMALL_ARMOR_WIDTH / 2, -LIGHTBAR_LENGTH / 2},
  {0, SMALL_ARMOR_WIDTH / 2, -LIGHTBAR_LENGTH / 2}};

Solver::Solver(const std::string & config_path) : R_gimbal2world_(Eigen::Matrix3d::Identity())
{
  auto yaml = YAML::LoadFile(config_path);

  auto R_gimbal2imubody_data = yaml["R_gimbal2imubody"].as<std::vector<double>>();
  auto R_camera2gimbal_data = yaml["R_camera2gimbal"].as<std::vector<double>>();
  auto t_camera2gimbal_data = yaml["t_camera2gimbal"].as<std::vector<double>>();
  R_gimbal2imubody_ = Eigen::Matrix<double, 3, 3, Eigen::RowMajor>(R_gimbal2imubody_data.data());
  R_camera2gimbal_ = Eigen::Matrix<double, 3, 3, Eigen::RowMajor>(R_camera2gimbal_data.data());
  t_camera2gimbal_ = Eigen::Matrix<double, 3, 1>(t_camera2gimbal_data.data());

  auto camera_matrix_data = yaml["camera_matrix"].as<std::vector<double>>();
  auto distort_coeffs_data = yaml["distort_coeffs"].as<std::vector<double>>();
  Eigen::Matrix<double, 3, 3, Eigen::RowMajor> camera_matrix(camera_matrix_data.data());
  Eigen::Matrix<double, 1, 5> distort_coeffs(distort_coeffs_data.data());
  cv::eigen2cv(camera_matrix, camera_matrix_);
  cv::eigen2cv(distort_coeffs, distort_coeffs_);
}

Eigen::Matrix3d Solver::R_gimbal2world() const { return R_gimbal2world_; }

void Solver::set_R_gimbal2world(const Eigen::Quaterniond & q)
{
  Eigen::Matrix3d R_imubody2imuabs = q.toRotationMatrix();
  R_gimbal2world_ = R_gimbal2imubody_.transpose() * R_imubody2imuabs * R_gimbal2imubody_;
}

//solvePnP（获得姿态）
void Solver::solve(Armor & armor) const
{
  armor.pose_valid = true;
  const auto & object_points =
    (armor.type == ArmorType::big) ? BIG_ARMOR_POINTS : SMALL_ARMOR_POINTS;

  cv::Vec3d rvec, tvec;
  cv::solvePnP(
    object_points, armor.points, camera_matrix_, distort_coeffs_, rvec, tvec, false,
    cv::SOLVEPNP_IPPE);

  Eigen::Vector3d xyz_in_camera;
  cv::cv2eigen(tvec, xyz_in_camera);
  armor.xyz_in_gimbal = R_camera2gimbal_ * xyz_in_camera + t_camera2gimbal_;
  armor.xyz_in_world = R_gimbal2world_ * armor.xyz_in_gimbal;

  cv::Mat rmat;
  cv::Rodrigues(rvec, rmat);
  Eigen::Matrix3d R_armor2camera;
  cv::cv2eigen(rmat, R_armor2camera);
  Eigen::Matrix3d R_armor2gimbal = R_camera2gimbal_ * R_armor2camera;
  Eigen::Matrix3d R_armor2world = R_gimbal2world_ * R_armor2gimbal;
  armor.ypr_in_gimbal = tools::eulers(R_armor2gimbal, 2, 1, 0);
  armor.ypr_in_world = tools::eulers(R_armor2world, 2, 1, 0);

  armor.ypd_in_world = tools::xyz2ypd(armor.xyz_in_world);

  // 平衡不做yaw优化，因为pitch假设不成立
  auto is_balance = (armor.type == ArmorType::big) &&
                    (armor.name == ArmorName::three || armor.name == ArmorName::four ||
                     armor.name == ArmorName::five);
  if (is_balance) return;

  optimize_yaw(armor);
}

std::vector<cv::Point2f> Solver::reproject_armor(
  const Eigen::Vector3d & xyz_in_world, double yaw, ArmorType type, ArmorName name) const
{
  auto sin_yaw = std::sin(yaw);
  auto cos_yaw = std::cos(yaw);

  auto pitch = (name == ArmorName::outpost) ? -15.0 * CV_PI / 180.0 : 15.0 * CV_PI / 180.0;
  auto sin_pitch = std::sin(pitch);
  auto cos_pitch = std::cos(pitch);

  // clang-format off
  const Eigen::Matrix3d R_armor2world {
    {cos_yaw * cos_pitch, -sin_yaw, cos_yaw * sin_pitch},
    {sin_yaw * cos_pitch,  cos_yaw, sin_yaw * sin_pitch},
    {         -sin_pitch,        0,           cos_pitch}
  };
  // clang-format on

  // get R_armor2camera t_armor2camera
  const Eigen::Vector3d & t_armor2world = xyz_in_world;
  Eigen::Matrix3d R_armor2camera =
    R_camera2gimbal_.transpose() * R_gimbal2world_.transpose() * R_armor2world;
  Eigen::Vector3d t_armor2camera =
    R_camera2gimbal_.transpose() * (R_gimbal2world_.transpose() * t_armor2world - t_camera2gimbal_);

  // get rvec tvec
  cv::Vec3d rvec;
  cv::Mat R_armor2camera_cv;
  cv::eigen2cv(R_armor2camera, R_armor2camera_cv);
  cv::Rodrigues(R_armor2camera_cv, rvec);
  cv::Vec3d tvec(t_armor2camera[0], t_armor2camera[1], t_armor2camera[2]);

  // reproject
  std::vector<cv::Point2f> image_points;
  const auto & object_points = (type == ArmorType::big) ? BIG_ARMOR_POINTS : SMALL_ARMOR_POINTS;
  cv::projectPoints(object_points, rvec, tvec, camera_matrix_, distort_coeffs_, image_points);
  return image_points;
}

double Solver::oupost_reprojection_error(Armor armor, const double & pitch)
{
  // solve
  const auto & object_points =
    (armor.type == ArmorType::big) ? BIG_ARMOR_POINTS : SMALL_ARMOR_POINTS;

  cv::Vec3d rvec, tvec;
  cv::solvePnP(
    object_points, armor.points, camera_matrix_, distort_coeffs_, rvec, tvec, false,
    cv::SOLVEPNP_IPPE);

  Eigen::Vector3d xyz_in_camera;
  cv::cv2eigen(tvec, xyz_in_camera);
  armor.xyz_in_gimbal = R_camera2gimbal_ * xyz_in_camera + t_camera2gimbal_;
  armor.xyz_in_world = R_gimbal2world_ * armor.xyz_in_gimbal;

  cv::Mat rmat;
  cv::Rodrigues(rvec, rmat);
  Eigen::Matrix3d R_armor2camera;
  cv::cv2eigen(rmat, R_armor2camera);
  Eigen::Matrix3d R_armor2gimbal = R_camera2gimbal_ * R_armor2camera;
  Eigen::Matrix3d R_armor2world = R_gimbal2world_ * R_armor2gimbal;
  armor.ypr_in_gimbal = tools::eulers(R_armor2gimbal, 2, 1, 0);
  armor.ypr_in_world = tools::eulers(R_armor2world, 2, 1, 0);

  armor.ypd_in_world = tools::xyz2ypd(armor.xyz_in_world);

  auto yaw = armor.ypr_in_world[0];
  auto xyz_in_world = armor.xyz_in_world;

  auto sin_yaw = std::sin(yaw);
  auto cos_yaw = std::cos(yaw);

  auto sin_pitch = std::sin(pitch);
  auto cos_pitch = std::cos(pitch);

  // clang-format off
  const Eigen::Matrix3d _R_armor2world {
    {cos_yaw * cos_pitch, -sin_yaw, cos_yaw * sin_pitch},
    {sin_yaw * cos_pitch,  cos_yaw, sin_yaw * sin_pitch},
    {         -sin_pitch,        0,           cos_pitch}
  };
  // clang-format on

  // get R_armor2camera t_armor2camera
  const Eigen::Vector3d & t_armor2world = xyz_in_world;
  Eigen::Matrix3d _R_armor2camera =
    R_camera2gimbal_.transpose() * R_gimbal2world_.transpose() * _R_armor2world;
  Eigen::Vector3d t_armor2camera =
    R_camera2gimbal_.transpose() * (R_gimbal2world_.transpose() * t_armor2world - t_camera2gimbal_);

  // get rvec tvec
  cv::Vec3d _rvec;
  cv::Mat R_armor2camera_cv;
  cv::eigen2cv(_R_armor2camera, R_armor2camera_cv);
  cv::Rodrigues(R_armor2camera_cv, _rvec);
  cv::Vec3d _tvec(t_armor2camera[0], t_armor2camera[1], t_armor2camera[2]);

  // reproject
  std::vector<cv::Point2f> image_points;
  cv::projectPoints(object_points, _rvec, _tvec, camera_matrix_, distort_coeffs_, image_points);

  auto error = 0.0;
  for (int i = 0; i < 4; i++) error += cv::norm(armor.points[i] - image_points[i]);
  return error;
}

void Solver::optimize_yaw(Armor & armor) const
{
  Eigen::Vector3d gimbal_ypr = tools::eulers(R_gimbal2world_, 2, 1, 0);

  constexpr double SEARCH_RANGE = 140;  // degree
  auto yaw0 = tools::limit_rad(gimbal_ypr[0] - SEARCH_RANGE / 2 * CV_PI / 180.0);

  auto min_error = 1e10;
  auto best_yaw = armor.ypr_in_world[0];

  for (int i = 0; i < SEARCH_RANGE; i++) {
    double yaw = tools::limit_rad(yaw0 + i * CV_PI / 180.0);
    auto error = armor_reprojection_error(armor, yaw, (i - SEARCH_RANGE / 2) * CV_PI / 180.0);

    if (error < min_error) {
      min_error = error;
      best_yaw = yaw;
    }
  }

  armor.yaw_raw = armor.ypr_in_world[0];
  armor.ypr_in_world[0] = best_yaw;
}

double Solver::SJTU_cost(
  const std::vector<cv::Point2f> & cv_refs, const std::vector<cv::Point2f> & cv_pts,
  const double & inclined) const
{
  std::size_t size = cv_refs.size();
  std::vector<Eigen::Vector2d> refs;
  std::vector<Eigen::Vector2d> pts;
  for (std::size_t i = 0u; i < size; ++i) {
    refs.emplace_back(cv_refs[i].x, cv_refs[i].y);
    pts.emplace_back(cv_pts[i].x, cv_pts[i].y);
  }
  double cost = 0.;
  for (std::size_t i = 0u; i < size; ++i) {
    std::size_t p = (i + 1u) % size;
    // i - p 构成线段。过程：先移动起点，再补长度，再旋转
    Eigen::Vector2d ref_d = refs[p] - refs[i];  // 标准
    Eigen::Vector2d pt_d = pts[p] - pts[i];
    // 长度差代价 + 起点差代价(1 / 2)（0 度左右应该抛弃)
    double pixel_dis =  // dis 是指方差平面内到原点的距离
      (0.5 * ((refs[i] - pts[i]).norm() + (refs[p] - pts[p]).norm()) +
       std::fabs(ref_d.norm() - pt_d.norm())) /
      ref_d.norm();
    double angular_dis = ref_d.norm() * tools::get_abs_angle(ref_d, pt_d) / ref_d.norm();
    // 平方可能是为了配合 sin 和 cos
    // 弧度差代价（0 度左右占比应该大）
    double cost_i =
      tools::square(pixel_dis * std::sin(inclined)) +
      tools::square(angular_dis * std::cos(inclined)) * 2.0;  // DETECTOR_ERROR_PIXEL_BY_SLOPE
    // 重投影像素误差越大，越相信斜率
    cost += std::sqrt(cost_i);
  }
  return cost;
}

double Solver::armor_reprojection_error(
  const Armor & armor, double yaw, const double & inclined) const
{
  auto image_points = reproject_armor(armor.xyz_in_world, yaw, armor.type, armor.name);
  auto error = 0.0;
  for (int i = 0; i < 4; i++) error += cv::norm(armor.points[i] - image_points[i]);
  // auto error = SJTU_cost(image_points, armor.points, inclined);

  return error;
}

// 世界坐标到像素坐标的转换
std::vector<cv::Point2f> Solver::world2pixel(const std::vector<cv::Point3f> & worldPoints)
{
  Eigen::Matrix3d R_world2camera = R_camera2gimbal_.transpose() * R_gimbal2world_.transpose();
  Eigen::Vector3d t_world2camera = -R_camera2gimbal_.transpose() * t_camera2gimbal_;

  cv::Mat rvec;
  cv::Mat tvec;
  cv::eigen2cv(R_world2camera, rvec);
  cv::eigen2cv(t_world2camera, tvec);

  std::vector<cv::Point3f> valid_world_points;
  for (const auto & world_point : worldPoints) {
    Eigen::Vector3d world_point_eigen(world_point.x, world_point.y, world_point.z);
    Eigen::Vector3d camera_point = R_world2camera * world_point_eigen + t_world2camera;

    if (camera_point.z() > 0) {
      valid_world_points.push_back(world_point);
    }
  }
  // 如果没有有效点，返回空vector
  if (valid_world_points.empty()) {
    return std::vector<cv::Point2f>();
  }
  std::vector<cv::Point2f> pixelPoints;
  cv::projectPoints(valid_world_points, rvec, tvec, camera_matrix_, distort_coeffs_, pixelPoints);
  return pixelPoints;
}

namespace
{
bool finite(double v) { return std::isfinite(v); }

bool finite3(const std::array<double, 3> & v)
{
  return finite(v[0]) && finite(v[1]) && finite(v[2]);
}

// 由本帧姿态四元数得到 R_gimbal2world 的**只读**副本。
// 契约：不使用正式 Solver 的可变全局姿态去猜对应时刻。
Eigen::Matrix3d gimbal2world_of(
  const auto_aim::core::FrameContext & frame, const Eigen::Matrix3d & R_gimbal2imubody)
{
  const auto & q = frame.pose.q_imubody_to_imuabs_wxyz;
  Eigen::Quaterniond quat(q[0], q[1], q[2], q[3]);
  quat.normalize();
  const Eigen::Matrix3d R_imubody2imuabs = quat.toRotationMatrix();
  return R_gimbal2imubody.transpose() * R_imubody2imuabs * R_gimbal2imubody;
}
}  // namespace

// 仅抽取当前 BIG/SMALL 常数作为 legacy_reference，未知类型返回空。
std::optional<roi::ArmorGeometry> Solver::legacy_reference_geometry(
  ArmorType type, ArmorName name) const
{
  // 当前源码只有两种装甲尺寸常数；其余组合没有已核实的资产。
  if (type != ArmorType::big && type != ArmorType::small) return std::nullopt;

  const auto & points =
    (type == ArmorType::big) ? BIG_ARMOR_POINTS : SMALL_ARMOR_POINTS;

  roi::ArmorGeometry geometry;

  // 物点：沿用当前常数，ID 按列出顺序（0..3）。
  // 顺序本身属于点义的一部分，由 keypoint_definition_key 一并声明。
  for (std::size_t i = 0; i < points.size(); ++i) {
    core::ObjectFeaturePoint p;
    p.id = static_cast<core::GeometryPointId>(i);
    p.position_armor_m = {points[i].x, points[i].y, points[i].z};
    geometry.pnp_object_points.push_back(p);
  }

  // 支撑区域：与 PnP 点相同（保守包络）。二者可以不同，但必须同刚体/版本。
  for (const auto & p : points) {
    geometry.roi_support_points_m.push_back({p.x, p.y, p.z});
  }

  // 倾角：当前源码的固定规则——前哨站 -15°，其余 +15°。
  geometry.pitch_rad = (name == ArmorName::outpost) ? -15.0 * CV_PI / 180.0
                                                    : 15.0 * CV_PI / 180.0;

  // 明确标为旧参考：这不是新屏幕的确认几何。
  geometry.evidence = core::GeometryEvidence::legacy_reference;
  geometry.feature_kind = core::FeatureKind::legacy_lightbar_endpoints;

  // 绑定实际权重与点义键，供 resolve_geometry 严格匹配。
  geometry.compatible_observation.weights_key =
    (type == ArmorType::big) ? "legacy_lightbar_big_armor_v1" : "legacy_lightbar_small_armor_v1";
  geometry.compatible_observation.keypoint_definition_key =
    "legacy_lightbar_endpoints_tl_tr_br_bl_v1";

  geometry.definition_key =
    std::string("legacy_") + ARMOR_TYPES[type] + "_" + ARMOR_NAMES[name];
  geometry.class_mapping_key = "armor_properties_v1";
  geometry.rigid_frame_key = "armor_rigid_v1";
  geometry.armor_name = ARMOR_NAMES[name];
  geometry.armor_type = ARMOR_TYPES[type];
  geometry.evidence_key = "legacy_constants_from_solver_cpp";

  return geometry;
}

std::optional<roi::ProjectedArmor> Solver::reproject_armor_checked(
  const roi::ArmorPose & armor, const roi::ArmorGeometry & geometry,
  const roi::FrameContext & frame, double min_depth_m) const
{
  // ---- 1. 输入合法性 ----
  if (!finite3(armor.center_world_m) || !finite(armor.yaw_rad) || !finite(min_depth_m)) {
    return std::nullopt;
  }
  if (!geometry.pitch_rad.has_value() || !finite(*geometry.pitch_rad)) {
    // 倾角未知就不投影；不拿默认值猜安装姿态。
    return std::nullopt;
  }
  if (geometry.roi_support_points_m.empty()) return std::nullopt;

  // ---- 2. 使用本帧姿态，不改 R_gimbal2world_ ----
  const Eigen::Matrix3d R_gimbal2world = gimbal2world_of(frame, R_gimbal2imubody_);

  const double yaw = armor.yaw_rad;
  const double pitch = *geometry.pitch_rad;

  const double sin_yaw = std::sin(yaw), cos_yaw = std::cos(yaw);
  const double sin_pitch = std::sin(pitch), cos_pitch = std::cos(pitch);

  // 与既有 reproject_armor 完全相同的装甲→世界旋转约定。
  const Eigen::Matrix3d R_armor2world{
    {cos_yaw * cos_pitch, -sin_yaw, cos_yaw * sin_pitch},
    {sin_yaw * cos_pitch, cos_yaw, sin_yaw * sin_pitch},
    {-sin_pitch, 0, cos_pitch}};

  const Eigen::Vector3d t_armor2world(armor.center_world_m[0], armor.center_world_m[1],
                                      armor.center_world_m[2]);

  const Eigen::Matrix3d R_armor2camera =
    R_camera2gimbal_.transpose() * R_gimbal2world.transpose() * R_armor2world;
  const Eigen::Vector3d t_armor2camera =
    R_camera2gimbal_.transpose() * (R_gimbal2world.transpose() * t_armor2world - t_camera2gimbal_);

  // ---- 3. 逐点检查相机深度，任何一点非正/非有限就整条失败 ----
  roi::ProjectedArmor projected;
  projected.model_index = armor.model_index;
  projected.geometry_key = geometry.definition_key;

  for (const auto & p : geometry.roi_support_points_m) {
    if (!finite3(p)) return std::nullopt;

    const Eigen::Vector3d point(p[0], p[1], p[2]);
    const Eigen::Vector3d in_camera = R_armor2camera * point + t_armor2camera;

    if (!finite(in_camera.x()) || !finite(in_camera.y()) || !finite(in_camera.z())) {
      return std::nullopt;
    }
    // 严格大于：深度等于 min_depth_m 或更近都不投影。
    if (!(in_camera.z() > min_depth_m)) return std::nullopt;

    projected.camera_depth_m.push_back(in_camera.z());
  }

  // ---- 4. 统一投影一次（使用原图 K/D）----
  cv::Vec3d rvec;
  cv::Mat R_armor2camera_cv;
  cv::eigen2cv(R_armor2camera, R_armor2camera_cv);
  cv::Rodrigues(R_armor2camera_cv, rvec);
  const cv::Vec3d tvec(t_armor2camera[0], t_armor2camera[1], t_armor2camera[2]);

  std::vector<cv::Point3f> object_points;
  object_points.reserve(geometry.roi_support_points_m.size());
  for (const auto & p : geometry.roi_support_points_m) {
    object_points.emplace_back(
      static_cast<float>(p[0]), static_cast<float>(p[1]), static_cast<float>(p[2]));
  }

  std::vector<cv::Point2f> image_points;
  cv::projectPoints(object_points, rvec, tvec, camera_matrix_, distort_coeffs_, image_points);

  if (image_points.size() != object_points.size()) return std::nullopt;

  for (const auto & q : image_points) {
    if (!finite(q.x) || !finite(q.y)) return std::nullopt;
    projected.support_points.push_back(core::PixelPoint{q.x, q.y});
  }

  return projected;
}


observation::PoseSolveResult Solver::solve_observations_checked(
  const observation::ObservationBatch & batch, const core::GeometryContext & geometry) const
{
  observation::PoseSolveResult result;
  result.key = batch.frame.key;

  // 本帧姿态：只读取快照，不改 R_gimbal2world_。
  const Eigen::Matrix3d R_gimbal2world = gimbal2world_of(batch.frame, R_gimbal2imubody_);

  for (const auto & observation : batch.observations) {
    // ---- 1. 解析几何：未知物点绝不调用 PnP ----
    const auto resolution =
      observation::resolve_geometry(observation, batch.definition, geometry);

    result.geometry_resolutions.push_back(resolution);

    if (!resolution.geometry.has_value() || !resolution.readiness.allow_pnp) {
      result.rejected.push_back({observation.id, resolution.reason});
      continue;
    }

    const auto & asset = *resolution.geometry;
    const auto & points = observation.geometry.corners;

    // 检测角点必须有限，否则 PnP 会返回垃圾。
    bool corners_ok = true;
    for (const auto & c : points) {
      if (!finite(c.x) || !finite(c.y)) {
        corners_ok = false;
        break;
      }
    }
    if (!corners_ok) {
      result.rejected.push_back({observation.id, observation::Rejection::invalid_geometry});
      continue;
    }

    // ---- 2. Join by physical ID, never by either vector's storage order. ----
    // Current adapter supports exactly IDs 0..3. If explicit image features are
    // present they are authoritative and must ALL be valid; no corners fallback.
    std::array<const core::ObjectFeaturePoint *, 4> objects{};
    bool correspondence_ok = asset.pnp_object_points.size() == 4;
    for (const auto & point : asset.pnp_object_points) {
      if (point.id >= objects.size() || objects[point.id]) { correspondence_ok=false; break; }
      objects[point.id] = &point;
    }
    std::array<core::PixelPoint, 4> pixels = points;
    if (!observation.physical_points.empty()) {
      correspondence_ok = correspondence_ok && observation.physical_points.size() == 4;
      std::array<bool, 4> seen{};
      for (const auto & point : observation.physical_points) {
        if (!point.valid || point.id >= seen.size() || seen[point.id] ||
            !finite(point.position.x) || !finite(point.position.y)) {
          correspondence_ok=false; break;
        }
        seen[point.id]=true;
        pixels[point.id]=point.position;
      }
      for (bool valid : seen) correspondence_ok = correspondence_ok && valid;
    }
    for (const auto * point : objects) correspondence_ok = correspondence_ok && point != nullptr;
    if (!correspondence_ok) {
      result.rejected.push_back({observation.id, observation::Rejection::unknown_point_correspondence});
      continue;
    }
    std::vector<cv::Point3f> object_points;
    std::vector<cv::Point2f> image_points;
    for (std::size_t id=0; id<4; ++id) {
      const auto & xyz=objects[id]->position_armor_m;
      object_points.emplace_back(static_cast<float>(xyz[0]),static_cast<float>(xyz[1]),static_cast<float>(xyz[2]));
      image_points.emplace_back(static_cast<float>(pixels[id].x),static_cast<float>(pixels[id].y));
    }

    // ---- 3. 求多解：一个检测的多个解是备选解释，不是多条观测 ----
    std::vector<cv::Mat> rvecs, tvecs;

    int solutions = 0;
    try {
      solutions = cv::solvePnPGeneric(
        object_points, image_points, camera_matrix_, distort_coeffs_, rvecs, tvecs,
        false, cv::SOLVEPNP_IPPE);
    } catch (const cv::Exception &) {
      // OpenCV 对退化输入可能抛异常；视为本次求解失败，不向上传播。
      result.rejected.push_back(
        {observation.id, observation::Rejection::pnp_failed});
      continue;
    }

    if (solutions <= 0 || rvecs.empty() || tvecs.empty()) {
      result.rejected.push_back({observation.id, observation::Rejection::pnp_failed});
      continue;
    }

    // ---- 4. 逐解检查深度/有限值，保留完整位姿 ----
    const std::size_t usable =
      std::min(static_cast<std::size_t>(solutions), std::min(rvecs.size(), tvecs.size()));

    std::vector<observation::PoseHypothesis> local;
    bool any_negative_depth = false;

    for (std::size_t h = 0; h < usable; ++h) {
      Eigen::Vector3d tvec;
      cv::cv2eigen(tvecs[h], tvec);
      if (!finite(tvec.x()) || !finite(tvec.y()) || !finite(tvec.z())) continue;

      cv::Mat rmat;
      cv::Rodrigues(rvecs[h], rmat);
      Eigen::Matrix3d R_armor2camera;
      cv::cv2eigen(rmat, R_armor2camera);

      // ---- 5. 角点在相机系的最小深度：必须严格为正 ----
      double min_depth = std::numeric_limits<double>::max();
      for (const auto & p : asset.pnp_object_points) {
        const Eigen::Vector3d point(p.position_armor_m[0], p.position_armor_m[1],
                                    p.position_armor_m[2]);
        const Eigen::Vector3d in_camera = R_armor2camera * point + tvec;
        if (!finite(in_camera.z())) {
          min_depth = std::numeric_limits<double>::lowest();
          break;
        }
        min_depth = std::min(min_depth, in_camera.z());
      }
      if (min_depth <= 0) {
        any_negative_depth = true;
        continue;
      }

      observation::PoseHypothesis hypothesis;
      hypothesis.observation_id = observation.id;
      hypothesis.hypothesis_id = h;

      // 装甲系 → 云台系 → 世界系
      const Eigen::Matrix3d R_armor2gimbal = R_camera2gimbal_ * R_armor2camera;
      const Eigen::Matrix3d R_armor2world = R_gimbal2world * R_armor2gimbal;
      const Eigen::Vector3d xyz_in_gimbal = R_camera2gimbal_ * tvec + t_camera2gimbal_;
      const Eigen::Vector3d xyz_in_world = R_gimbal2world * xyz_in_gimbal;

      const Eigen::Vector3d ypd = tools::xyz2ypd(xyz_in_world);
      const Eigen::Vector3d ypr_world = tools::eulers(R_armor2world, 2, 1, 0);

      // 四维观测：yaw / pitch / distance / armor_yaw，与既有测量定义一致。
      hypothesis.measurement = {ypd[0], ypd[1], ypd[2], ypr_world[0]};

      hypothesis.translation_camera_m = {tvec.x(), tvec.y(), tvec.z()};
      const Eigen::Quaterniond q(R_armor2camera);
      hypothesis.q_armor_to_camera_wxyz = {
        q.w(), q.x(), q.y(), q.z()};

      hypothesis.minimum_corner_depth_m = min_depth;
      hypothesis.geometry_key = asset.definition_key;

      // 重投影误差：用真实 K/D 独立算一次，作为该解的诊断量。
      std::vector<cv::Point2f> reprojected;
      cv::projectPoints(
        object_points, rvecs[h], tvecs[h], camera_matrix_, distort_coeffs_, reprojected);
      double total = 0;
      if (reprojected.size() == image_points.size()) {
        for (std::size_t i = 0; i < image_points.size(); ++i) {
          total += cv::norm(image_points[i] - reprojected[i]);
        }
        total /= static_cast<double>(image_points.size());
      }
      hypothesis.reprojection_error_px = total;

      local.push_back(std::move(hypothesis));
    }

    if (local.empty()) {
      // 所有解都被负深度或非有限值淘汰。
      result.rejected.push_back(
        {observation.id, any_negative_depth ? observation::Rejection::negative_depth
                                            : observation::Rejection::non_finite_pose});
      continue;
    }

    // 多个解全部保留：单帧无法确定哪个是正确 3D，交给整帧关联判别。
    for (auto & h : local) result.hypotheses.push_back(std::move(h));
  }

  return result;
}

void Solver::apply_checked_pose(Armor & armor, const observation::PoseHypothesis & pose,
                                const core::FrameContext & frame) const
{
  const auto & t = pose.translation_camera_m;
  armor.xyz_in_gimbal = R_camera2gimbal_ * Eigen::Vector3d(t[0],t[1],t[2]) + t_camera2gimbal_;
  armor.xyz_in_world = gimbal2world_of(frame, R_gimbal2imubody_) * armor.xyz_in_gimbal;
  armor.ypd_in_world = tools::xyz2ypd(armor.xyz_in_world);
  armor.ypr_in_world[0] = pose.measurement[3];
  armor.pose_valid = armor.xyz_in_gimbal.allFinite() && armor.xyz_in_gimbal.norm() > 0;
}

}  // namespace auto_aim