// M05 验收：g2_one_to_one_association / g2_same_class_two_vehicles
//              g2_class_geometry_compatibility / g2_unknown_candidate_isolation
//
// 核心命题：
//   - 一帧内每条观测最多匹配一个模型索引，每个索引最多被一条观测占用；
//   - 同一观测的多个 PnP 解是**备选**，不是多条独立观测；
//   - 两辆同类车不能靠"同号码/同尺寸"合并成一个目标；
//   - 类别/几何不兼容的候选明确拒绝；
//   - 未知候选只拒绝自己，不影响合法 prior。
#include <cmath>
#include <cstdio>
#include <string>

#include "tasks/auto_aim/core/estimate.hpp"
#include "tasks/auto_aim/observation/association.hpp"

namespace
{
int g_checks = 0;
int g_failures = 0;

void check(bool ok, const std::string & what)
{
  ++g_checks;
  if (!ok) {
    ++g_failures;
    std::printf("FAIL %s\n", what.c_str());
  }
}

constexpr double kPi = 3.14159265358979323846;

auto_aim::core::StateCovariance diagonal_covariance(double translation, double yaw)
{
  auto_aim::core::StateCovariance c{};
  for (std::size_t i = 0; i < auto_aim::core::state_dimension; ++i) c[i][i] = 1e-6;
  c[0][0] = translation;
  c[2][2] = translation;
  c[4][4] = translation;
  c[6][6] = yaw;
  return c;
}

auto_aim::core::EstimateSnapshot make_prior(double cx, double cy, double yaw)
{
  auto_aim::core::EstimateSnapshot s;
  using C = auto_aim::core::StateComponent;
  s.mean.values[static_cast<std::size_t>(C::center_x)] = cx;
  s.mean.values[static_cast<std::size_t>(C::center_y)] = cy;
  s.mean.values[static_cast<std::size_t>(C::center_z)] = 0.0;
  s.mean.values[static_cast<std::size_t>(C::yaw)] = yaw;
  s.mean.values[static_cast<std::size_t>(C::radius)] = 0.35;
  s.covariance = diagonal_covariance(0.01, 0.01);
  s.model.armor_count = 3;
  s.model.rules.kind = auto_aim::core::ModelKind::normal;
  s.model.armor_name = "three";
  s.model.armor_type = "small";
  s.model.geometry.definition_key = "synthetic_def_v1";
  s.target_generation = 1;
  s.state_revision = 3;
  s.initialization = auto_aim::core::Initialization::valid;
  s.state_time = auto_aim::core::TimePoint{std::chrono::milliseconds(1000)};
  return s;
}

// 由 prior 与模型索引算出该装甲的精确观测（作为"完美 PnP"输入）。
auto_aim::observation::Measurement4 truth_measurement(
  const auto_aim::core::EstimateSnapshot & prior, std::size_t id)
{
  using C = auto_aim::core::StateComponent;
  const std::size_t n = prior.model.armor_count;
  const double yaw = prior.mean.values[static_cast<std::size_t>(C::yaw)];
  const double r = prior.mean.values[static_cast<std::size_t>(C::radius)];
  const double z = prior.mean.values[static_cast<std::size_t>(C::center_z)];
  const double angle = yaw + static_cast<double>(id) * 2.0 * kPi / static_cast<double>(n);
  const double x = prior.mean.values[static_cast<std::size_t>(C::center_x)] - r * std::cos(angle);
  const double y = prior.mean.values[static_cast<std::size_t>(C::center_y)] - r * std::sin(angle);
  const double d = std::sqrt(x * x + y * y + z * z);
  return {std::atan2(y, x), std::atan2(z, std::sqrt(x * x + y * y)), d, angle};
}

auto_aim::observation::PoseHypothesis make_hypothesis(
  auto_aim::observation::ObservationId id, std::size_t hypothesis_index,
  const auto_aim::observation::Measurement4 & measurement, double reproj = 0.5)
{
  auto_aim::observation::PoseHypothesis h;
  h.observation_id = id;
  h.hypothesis_id = hypothesis_index;
  h.measurement = measurement;
  h.translation_camera_m = {measurement[2], 0.0, 0.0};
  h.minimum_corner_depth_m = measurement[2];
  h.reprojection_error_px = reproj;
  h.geometry_key = "synthetic_def_v1";
  return h;
}

auto_aim::observation::ObservationBatch make_batch(
  const std::vector<auto_aim::observation::ObservationId> & ids)
{
  auto_aim::observation::ObservationBatch b;
  b.frame.key.stream_epoch = 1;
  b.frame.key.frame_id = 10;
  b.frame.timing.image_time = auto_aim::core::TimePoint{std::chrono::milliseconds(1000)};
  b.definition.weights_key = "synthetic_weights_v1";
  b.definition.keypoint_definition_key = "synthetic_corners_v1";
  for (auto id : ids) {
    auto_aim::observation::ImageDetection d;
    d.id = id;
    b.observations.push_back(d);
  }
  return b;
}

auto_aim::observation::AssociationConfig make_config()
{
  auto_aim::observation::AssociationConfig c;
  c.nis_upper_probability = 0.95;  // 4 维 95% = 9.487729
  c.max_reprojection_error_px = 10.0;
  c.min_camera_depth_m = 0.1;
  return c;
}

}  // namespace

int main()
{
  using namespace auto_aim;

  std::printf("1) exactly one observation is matched to exactly one model index\n");
  {
    const auto prior = make_prior(5.0, 0.0, 0.0);
    const auto batch = make_batch({101});

    observation::PoseSolveResult poses;
    poses.hypotheses.push_back(make_hypothesis(101, 0, truth_measurement(prior, 0)));

    const auto accepted = observation::associate_frame(prior, batch, poses, make_config());

    check(accepted.matches.size() == 1, "the true armor must be matched exactly once");
    if (accepted.matches.size() == 1) {
      check(accepted.matches[0].observation_id == 101, "to the right observation");
      check(accepted.matches[0].model_index == 0, "and to the right model index");
      check(accepted.matches[0].innovation.accepted, "with an accepted innovation");
      check(
        accepted.matches[0].innovation.nis < 1e-6,
        "and a NIS near zero for an exact measurement");
    }
  }

  std::printf("2) one model index cannot be claimed by two observations\n");
  {
    const auto prior = make_prior(5.0, 0.0, 0.0);
    const auto truth = truth_measurement(prior, 0);
    const auto batch = make_batch({201, 202});  // 同一块装甲被两条检测报告

    observation::PoseSolveResult poses;
    poses.hypotheses.push_back(make_hypothesis(201, 0, truth));
    poses.hypotheses.push_back(make_hypothesis(202, 0, truth));

    const auto accepted = observation::associate_frame(prior, batch, poses, make_config());

    check(accepted.matches.size() == 1, "only one of the duplicates may win the model index");
    check(!accepted.rejected.empty(), "the loser must be reported, not silently dropped");
  }

  std::printf("3) multiple PnP solutions for one observation are alternatives, not two matches\n");
  {
    const auto prior = make_prior(5.0, 0.0, 0.0);
    const auto truth = truth_measurement(prior, 0);
    const auto batch = make_batch({301});

    observation::PoseSolveResult poses;
    poses.hypotheses.push_back(make_hypothesis(301, 0, truth));
    auto mirrored = truth;
    mirrored[0] += 0.35;  // 同一观测的镜像解释
    poses.hypotheses.push_back(make_hypothesis(301, 1, mirrored));

    const auto accepted = observation::associate_frame(prior, batch, poses, make_config());

    check(accepted.matches.size() == 1, "two hypotheses of one observation is still one match");
    if (!accepted.matches.empty()) {
      check(accepted.matches[0].observation_id == 301, "the match belongs to that observation");
      check(
        accepted.matches[0].innovation.nis < 1e-6,
        "and the better hypothesis (the true one) is chosen");
    }
  }

  std::printf("4) a same-class vehicle elsewhere does not steal an occupied index\n");
  {
    const auto prior = make_prior(5.0, 0.0, 0.0);
    const auto truth = truth_measurement(prior, 0);
    const auto batch = make_batch({401, 402});

    observation::PoseSolveResult poses;
    poses.hypotheses.push_back(make_hypothesis(401, 0, truth));
    auto other = truth;
    other[0] = truth[0] + 1.2;
    other[2] = truth[2] + 3.0;
    poses.hypotheses.push_back(make_hypothesis(402, 0, other));

    const auto accepted = observation::associate_frame(prior, batch, poses, make_config());

    check(accepted.matches.size() == 1, "only the geometrically consistent vehicle is accepted");
    if (!accepted.matches.empty()) {
      check(accepted.matches[0].observation_id == 401, "and it is the consistent one");
    }
    check(!accepted.rejected.empty(), "the other vehicle is rejected, not merged");
  }

  std::printf("5) two distinct observations can each claim a different index\n");
  {
    const auto prior = make_prior(5.0, 0.0, 0.0);
    const auto batch = make_batch({501, 502});

    observation::PoseSolveResult poses;
    poses.hypotheses.push_back(make_hypothesis(501, 0, truth_measurement(prior, 0)));
    poses.hypotheses.push_back(make_hypothesis(502, 0, truth_measurement(prior, 2)));

    const auto accepted = observation::associate_frame(prior, batch, poses, make_config());

    check(accepted.matches.size() == 2, "two consistent armors both match");
    if (accepted.matches.size() == 2) {
      check(
        accepted.matches[0].model_index != accepted.matches[1].model_index,
        "and they occupy different model indices");
    }
  }

  std::printf("6) a geometry key incompatible with the prior is rejected\n");
  {
    const auto prior = make_prior(5.0, 0.0, 0.0);
    const auto batch = make_batch({601});

    auto hypothesis = make_hypothesis(601, 0, truth_measurement(prior, 0));
    hypothesis.geometry_key = "another_def_v2";

    observation::PoseSolveResult poses;
    poses.hypotheses.push_back(hypothesis);

    const auto accepted = observation::associate_frame(prior, batch, poses, make_config());

    check(accepted.matches.empty(), "a geometry revision change must invalidate the candidate");
    check(!accepted.rejected.empty(), "and be reported");
    if (!accepted.rejected.empty()) {
      check(
        accepted.rejected[0].reason == observation::Rejection::geometry_definition_mismatch,
        "with a definition mismatch reason");
    }
  }

  std::printf("7) reprojection and depth limits are enforced at association\n");
  {
    const auto prior = make_prior(5.0, 0.0, 0.0);
    const auto batch = make_batch({701});

    {
      observation::PoseSolveResult poses;
      poses.hypotheses.push_back(make_hypothesis(701, 0, truth_measurement(prior, 0), 50.0));
      const auto accepted = observation::associate_frame(prior, batch, poses, make_config());
      check(accepted.matches.empty(), "a large reprojection error must be rejected");
    }
    {
      auto h = make_hypothesis(701, 0, truth_measurement(prior, 0));
      h.minimum_corner_depth_m = 0.01;
      observation::PoseSolveResult poses;
      poses.hypotheses.push_back(h);
      const auto accepted = observation::associate_frame(prior, batch, poses, make_config());
      check(accepted.matches.empty(), "a too-shallow hypothesis must be rejected");
    }
    {
      auto h = make_hypothesis(701, 0, truth_measurement(prior, 0));
      h.measurement[1] = std::nan("");
      observation::PoseSolveResult poses;
      poses.hypotheses.push_back(h);
      const auto accepted = observation::associate_frame(prior, batch, poses, make_config());
      check(accepted.matches.empty(), "a non-finite measurement must be rejected");
    }
  }

  std::printf("8) an unconfirmed model produces no association at all\n");
  {
    auto prior = make_prior(5.0, 0.0, 0.0);
    prior.model.armor_count = 5;

    const auto batch = make_batch({801});
    observation::PoseSolveResult poses;
    poses.hypotheses.push_back(make_hypothesis(801, 0, truth_measurement(make_prior(5, 0, 0), 0)));

    const auto accepted = observation::associate_frame(prior, batch, poses, make_config());

    check(accepted.matches.empty(), "an unconfirmed armor count must not be associated");
    check(!accepted.rejected.empty(), "and the observations must be reported as unmatched");
  }

  std::printf("9) association never invents a NIS threshold\n");
  {
    auto config = make_config();
    config.nis_upper_probability.reset();

    const auto prior = make_prior(5.0, 0.0, 0.0);
    const auto batch = make_batch({901});
    observation::PoseSolveResult poses;
    poses.hypotheses.push_back(make_hypothesis(901, 0, truth_measurement(prior, 0)));

    const auto accepted = observation::associate_frame(prior, batch, poses, config);
    check(
      accepted.matches.empty(), "without a configured upper probability no NIS gating is invented");
  }

  std::printf("10) the accepted batch carries the prior's provenance\n");
  {
    const auto prior = make_prior(5.0, 0.0, 0.0);
    const auto batch = make_batch({1001});
    observation::PoseSolveResult poses;
    poses.hypotheses.push_back(make_hypothesis(1001, 0, truth_measurement(prior, 0)));

    const auto accepted = observation::associate_frame(prior, batch, poses, make_config());
    check(accepted.key.frame_id == batch.frame.key.frame_id, "the frame key is carried over");
    check(accepted.image_time == batch.frame.timing.image_time, "the image time is carried over");
    check(accepted.prior_state_time == prior.state_time, "the prior state time is recorded");
    check(accepted.target_generation == prior.target_generation, "the generation is recorded");
    check(
      accepted.geometry_catalog_revision == prior.model.geometry_catalog_revision,
      "the geometry revision is recorded");
  }

  std::printf("m05_association_one_to_one: %d checks, %d failures\n", g_checks, g_failures);
  return g_failures == 0 ? 0 : 1;
}
