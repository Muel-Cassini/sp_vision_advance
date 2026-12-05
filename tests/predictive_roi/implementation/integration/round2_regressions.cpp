#define main original_m05_main
#include "tests/predictive_roi/implementation/m05/m05_track_frame_transaction.cpp"
#undef main
#include "tasks/auto_aim/runtime/frame_processor.hpp"
#include "tasks/auto_aim/roi/snapshot.hpp"
#include "tasks/auto_aim/roi/pipeline.hpp"
#include <fstream>
#include <filesystem>
#include <unistd.h>
#include "tasks/auto_aim/yolo.hpp"
#include "tasks/auto_aim/aimer.hpp"
#include "tasks/auto_aim/shooter.hpp"
#include "tasks/omniperception/decider.hpp"
#include "tools/math_tools.hpp"
#include <yaml-cpp/yaml.h>

namespace auto_aim {
struct TargetTransactionProbe {
  static core::CommitReceipt initialize(Target & target, const observation::InitializationCandidate & candidate) {
    return target.commit_initial_estimate(candidate);
  }
  static core::CommitReceipt measure(Target & target, const core::FrameCommitContext & transaction,
                                    const core::EstimateSnapshot & prior) {
    return target.commit_associated_frame(transaction, prior, {});
  }
};
}

int main() {
  using namespace auto_aim;
  const std::string root = M05_REPOSITORY_ROOT;
  Solver solver(root + "/configs/standard3.yaml");
  Tracker tracker(root + "/configs/standard3.yaml", solver);
  const auto geometry = make_context();
  const auto init = make_initialization_config();
  const auto assoc = make_association_config();
  const auto corners = solver.reproject_armor(Eigen::Vector3d(6,0,0), kPi, ArmorType::small, ArmorName::three);
  auto frame = make_frame(1,1000);
  std::list<Armor> armors{make_armor(11,corners)};
  auto evidence = make_evidence(frame.key,11,corners);
  auto first = tracker.track_frame(armors,frame,full_eligibility(),evidence,assoc,geometry,init,{},identity_transform(frame.key));
  check(first.commit.state_written, "setup initializes real PnP fixture");
  const auto & s = *first.estimate;
  const auto batch = observation::build_observation_batch(armors,evidence,frame);
  const auto poses = solver.solve_observations_checked(*batch.batch,geometry);
  const auto selected = observation::select_initial_observation(*batch.batch,poses,assoc);
  const auto candidates = core::enumerate_model_armors(s);
  const auto & a0 = candidates.front();
  const auto & z = selected->measurement;
  Eigen::Vector3d actual{z[2]*cos(z[1])*cos(z[0]),z[2]*cos(z[1])*sin(z[0]),z[2]*sin(z[1])};
  Eigen::Vector3d predicted{a0.center_world_m[0],a0.center_world_m[1],a0.center_world_m[2]};
  std::printf("INIT: image PnP x=%.6f, candidate-0 x=%.6f; position error=%.6f m; yaw error=%.6f rad\n",actual.x(),predicted.x(),(actual-predicted).norm(),fabs(tools::limit_rad(a0.yaw_rad-z[3])));
  check((actual-predicted).norm()<1e-5 && fabs(tools::limit_rad(a0.yaw_rad-z[3]))<1e-5,"initialized model must reproduce the consumed observation");
  roi::RoiConfig roi_config; roi_config.enabled=true;
  auto next = make_frame(1,1016); next.key.stream_epoch=2;
  const auto prediction=roi::predict_to_frame(s,next,full_eligibility(),geometry,roi_config);
  std::printf("EPOCH: old=%llu new=%llu prediction_present=%d\n",s.source_frame.stream_epoch,next.key.stream_epoch,(int)prediction.estimate.has_value());
  check(!prediction.estimate,"snapshot from old stream must not authorize new-stream ROI");
  roi::PipelineConfig pipeline;
  pipeline.profile=core::ExecutionProfile::corrected_baseline;
  pipeline.geometry=geometry; pipeline.roi.enabled=true;
  pipeline.roi.min_camera_depth_m=.1; pipeline.roi.padding_ratio=.25;
  pipeline.roi.min_padding_px=12; pipeline.roi.min_crop_size=core::ImageSize{64,64};
  pipeline.roi.max_crop_area_ratio=.8;
  const auto planned=roi::prepare_frame(next,full_eligibility(),tracker,solver,{},pipeline,{});
  std::printf("EPOCH PLAN: mode=%d (predicted_roi=%d), crop=%d\n",(int)planned.plan.mode,(int)roi::DetectionMode::predicted_roi,(int)planned.plan.crop.has_value());
  check(planned.plan.mode==roi::DetectionMode::full_search,"new epoch must execute full search before tracker reset");
  auto new_geometry=geometry;new_geometry.catalog.revision="synthetic-catalog-rev-2";
  auto same_stream=make_frame(2,1016);
  const auto stale_asset=roi::prepare_frame(same_stream,full_eligibility(),tracker,solver,{},[&] {auto c=pipeline;c.geometry=new_geometry;return c;}(),{});
  std::printf("GEOMETRY REVISION: mode=%d (predicted_roi=%d), crop=%d\n",(int)stale_asset.plan.mode,(int)roi::DetectionMode::predicted_roi,(int)stale_asset.plan.crop.has_value());
  check(stale_asset.plan.mode==roi::DetectionMode::full_search,"changed geometry catalog must invalidate old ROI before detection");
  auto remapped=evidence.detections.front();remapped.classes.mapping_key="different-class-map";
  const auto wrongmap=observation::resolve_geometry(remapped,evidence.definition,geometry);
  std::printf("CLASS MAP: observed='%s', geometry='%s', allowed_pnp=%d\n",remapped.classes.mapping_key.c_str(),geometry.catalog.definitions.front().class_mapping_key.c_str(),wrongmap.readiness.allow_pnp);
  check(!wrongmap.readiness.allow_pnp,"different class mapping cannot authorize the same geometry");
  for(int n=2;n<=4;++n) {
    auto changed=make_frame(n,1000+16*n); changed.calibration_key="new-calibration";
    std::list<Armor> current{make_armor(n+10,corners)};
    auto ev=make_evidence(changed.key,n+10,corners);
    const auto result=tracker.track_frame(current,changed,full_eligibility(),ev,assoc,geometry,init,{},identity_transform(changed.key));
    std::printf("CALIBRATION: frame=%d kind=%d state_written=%d failure=%d\n",n,(int)result.commit.kind,result.commit.state_written,(int)result.commit.failure);
    if(n==3) {
      check(result.commit.state_written && result.commit.kind==core::CommitKind::initialization,"new calibration can initialize on frame after reset");
      check(result.estimate && result.estimate->calibration_key == changed.calibration_key,
        "reinitialization binds the new calibration in the exported formal state");
      if (result.targets && !result.targets->empty()) {
        auto target = result.targets->front();
        const auto before = *target.kinematic_snapshot().estimate;
        core::FrameCommitContext wrong;
        wrong.kind = core::CommitKind::measurement;
        wrong.key = {changed.key.stream_epoch, changed.key.frame_id + 1};
        wrong.image_time = changed.timing.image_time + std::chrono::milliseconds(16);
        wrong.expected = target.commit_cursor();
        wrong.calibration_key = frame.calibration_key;
        const auto receipt = TargetTransactionProbe::measure(target, wrong, before);
        check(!receipt.state_written && receipt.failure == core::CommitFailure::calibration_mismatch,
          "formal measurement still rejects the old calibration after successful rebinding");
        const auto after = *target.kinematic_snapshot().estimate;
        check(after.mean.values == before.mean.values && after.covariance == before.covariance &&
          after.state_revision == before.state_revision && after.state_time == before.state_time &&
          after.calibration_key == before.calibration_key &&
          after.last_accepted_observation_time == before.last_accepted_observation_time,
          "rejected old-calibration measurement cannot change state, assets or observation age");
      } else check(false, "reinitialized tracker exports the formal Target used by control");
    }
  }
  const std::string file=root+"/build/round2-config-"+std::to_string(getpid())+".yaml";
  {std::ofstream out(file); out << R"YAML(
pipeline: {profile: corrected_baseline, revision: reviewer}
geometry:
  policy: require_confirmed
  catalog_revision: synthetic-catalog-rev-1
  definitions:
    - definition_key: synthetic_small_v1
      evidence: confirmed
      evidence_key: synthetic_test_asset
      feature_kind: rigid_panel_corners
      weights_key: synthetic_weights_v1
      keypoint_definition_key: synthetic_corners_tl_tr_bl_br_v1
      class_mapping_key: armor_properties_v1
      rigid_frame_key: armor_rigid_v1
      armor_name: three
      armor_type: small
      pitch_rad: 0.2617993878
      pnp_object_points: [[0,0.0675,0.028],[0,-0.0675,0.028],[0,-0.0675,-0.028],[0,0.0675,-0.028]]
      roi_support_points_m: [[0,0.0675,0.028],[0,-0.0675,0.028],[0,-0.0675,-0.028],[0,0.0675,-0.028]]
initialization:
  model_rules:
    - geometry_definition_key: synthetic_small_v1
      model_kind: normal
      armor_count: 3
      armor_name: three
      armor_type: small
      geometry_catalog_revision: synthetic-catalog-rev-1
      initial_radius_m: 0.35
      p0_diagonal: [0.05,0.05,0.05,0.05,0.05,0.05,0.05,0.05,0.05,0.05,0.05]
      evidence_key: synthetic_rule_v1
)YAML";}
  const auto config=runtime::load_runtime_config(file);
  const auto & asset=config->pipeline.geometry.catalog.definitions[0];
  std::printf("YAML: weights='%s' keypoints='%s' feature_kind=%d point_ids=%u,%u,%u,%u init_geometry='%s'\n",asset.compatible_observation.weights_key.c_str(),asset.compatible_observation.keypoint_definition_key.c_str(),(int)asset.feature_kind,asset.pnp_object_points[0].id,asset.pnp_object_points[1].id,asset.pnp_object_points[2].id,asset.pnp_object_points[3].id,config->initialization.model_rules[0].model.geometry.definition_key.c_str());
  check(!asset.compatible_observation.weights_key.empty() && asset.pnp_object_points[0].id != asset.pnp_object_points[1].id,"YAML must preserve usable geometry bindings and point IDs");
  check(!config->initialization.model_rules[0].model.geometry.definition_key.empty(),"YAML initialization must bind declared geometry");

  // The accepted observation must be exactly reconstructed without any motion.
  for (const auto count : {2u,3u,4u}) {
    auto rule = init.model_rules.front(); rule.model.armor_count = count;
    rule.model.rules.kind = count==2 ? core::ModelKind::balance : count==3 ? core::ModelKind::outpost : core::ModelKind::normal;
    core::FrameCommitContext tx; tx.key=frame.key;tx.image_time=frame.timing.image_time;
    tx.kind=core::CommitKind::initialization;tx.calibration_key=frame.calibration_key;
    tx.geometry_catalog_revision=geometry.catalog.revision;
    const auto resolution=observation::resolve_geometry(batch.batch->observations.front(),evidence.definition,geometry);
    const auto candidate=observation::make_initial_estimate(*selected,resolution,rule,frame,tx,1);
    check(candidate.candidate.has_value(), "2/3/4 block rule creates an initial estimate");
    if (!candidate.candidate) continue;
    const auto zero=core::propagate_estimate(candidate.candidate->estimate,frame.timing.image_time);
    const auto rebuilt=core::enumerate_model_armors(*zero.estimate);
    Eigen::Vector3d position(rebuilt[0].center_world_m.data());
    check(rebuilt.size()==count && (position-actual).norm()<1e-6 &&
      fabs(tools::limit_rad(rebuilt[0].yaw_rad-z[3]))<1e-6,
      "zero-time model enumeration reproduces the consumed position and yaw for 2/3/4 plates");
    Target committed;
    const auto receipt = TargetTransactionProbe::initialize(committed, *candidate.candidate);
    check(receipt.state_written, "2/3/4 plate candidate enters the real Target initialization transaction");
    if (!receipt.state_written) continue;
    const auto target_armors = committed.armor_xyza_list();
    check(target_armors.size() == count && (target_armors[0].head(3)-actual).norm()<1e-6 &&
      std::abs(tools::limit_rad(target_armors[0][3]-z[3]))<1e-6,
      "Target observation equation reconstructs the same consumed plate for 2/3/4 models");
    Aimer aimer(root + "/configs/standard3.yaml");
    const auto command = aimer.aim({committed}, frame.timing.image_time, 25, false);
    check(command.control && aimer.debug_aim_point.valid &&
      (aimer.debug_aim_point.xyza.head(3)-actual).norm()<1e-6 &&
      std::abs(tools::limit_rad(aimer.debug_aim_point.xyza[3]-z[3]))<1e-6,
      "actual Aimer selects the consumed plate with the same initial position and yaw");
  }
  for (const std::string mapping : {"armor_properties_v1", "", "different-class-map"}) {
    auto observation=evidence.detections.front(); observation.classes.mapping_key=mapping;
    const auto resolution=observation::resolve_geometry(observation,evidence.definition,geometry);
    check(resolution.readiness.allow_pnp == (mapping=="armor_properties_v1"),
      "mapping must be present and match the supported interpreter");
  }
  auto unsupported=geometry;
  unsupported.catalog.definitions.front().class_mapping_key="future-map";
  auto unknown=evidence.detections.front();unknown.classes.mapping_key="future-map";
  check(!observation::resolve_geometry(unknown,evidence.definition,unsupported).readiness.allow_pnp,
    "equal but unsupported mapping keys cannot authorize geometry");

  // Exercise YAML -> real decoder -> checked PnP -> formal initialization.
  // The detector receives a known synthetic tensor; no model detection claim.
  auto yaml=YAML::LoadFile(root+"/configs/standard3.yaml");
  const auto review=YAML::LoadFile(root+"/configs/predictive_roi.review.yaml");
  for(const auto & node:review) yaml[node.first.as<std::string>()]=YAML::Clone(node.second);
  const auto declarations=YAML::LoadFile(file);
  yaml["geometry"]=YAML::Clone(declarations["geometry"]);
  yaml["initialization"]=YAML::Clone(declarations["initialization"]);
  yaml["device"]="CPU";yaml["yolov5_model_path"]=root+"/assets/yolov5.xml";
  yaml["classify_model"]=root+"/assets/tiny_resnet.onnx";yaml["use_traditional"]=false;
  yaml["association"]["max_reprojection_error_px"]=4.;
  const auto backend_config=file+".backend.yaml";
  {std::ofstream f(backend_config);f<<yaml;}
  YOLO detector(backend_config,false);
  const auto definition=detector.roi_capabilities().definition;
  yaml["geometry"]["definitions"][0]["weights_key"]=definition.weights_key;
  yaml["geometry"]["definitions"][0]["keypoint_definition_key"]=definition.keypoint_definition_key;
  {std::ofstream f(backend_config);f<<yaml;}
  const auto loaded=runtime::load_runtime_config(backend_config);
  check(runtime::validate_runtime_config(*loaded,detector.roi_capabilities()).empty(),
    "real runtime validators accept the complete YAML fixture");
  for(const auto explicit_ids : {false,true}) {
    if(explicit_ids) {
      auto points=yaml["geometry"]["definitions"][0]["pnp_object_points"];
      for(std::size_t i=0;i<points.size();++i) {
        YAML::Node point;point["id"]=static_cast<int>(i);point["position_m"]=YAML::Clone(points[i]);
        points[i]=point;
      }
      {std::ofstream f(backend_config);f<<yaml;}
    }
    const auto runtime_config=runtime::load_runtime_config(backend_config);
    Tracker from_yaml(backend_config,solver);
    auto f=make_frame(1,2000);
    auto transform=identity_transform(f.key);transform.original_size=f.original_size;
    transform.crop={0,0,1440,1080};transform.network_size=f.original_size;
    transform.resized_size=f.original_size;transform.scale_x=1;transform.scale_y=1;
    transform.pad_right=0;transform.pad_bottom=0;
    cv::Mat tensor=cv::Mat::zeros(1,22,CV_32F);
    const int order[]{0,3,2,1};
    for(int i=0;i<4;++i){tensor.at<float>(0,i*2)=corners[order[i]].x;tensor.at<float>(0,i*2+1)=corners[order[i]].y;}
    tensor.at<float>(0,8)=10;tensor.at<float>(0,10)=10;tensor.at<float>(0,16)=10;
    auto decoded=roi::decode_yolov5_output(tensor,f.key);decoded.definition=definition;
    cv::Mat image(1080,1440,CV_8UC3,cv::Scalar::all(0));
    auto detection=detector.finish_decoded_frame(decoded,transform,image,observation::CornerRefinementPolicy::detector_only);
    check(detection.armors.size()==1,"YAML chain retains a nonempty decoded detection");
    const auto result=from_yaml.track_frame(detection.armors,f,full_eligibility(),*detection.evidence,
      runtime_config->pipeline.association,runtime_config->pipeline.geometry,runtime_config->initialization,{},transform);
    check(result.commit.state_written && result.commit.kind==core::CommitKind::initialization &&
      result.commit.consumed_observation_ids.size()==1,
      "YAML-loaded assets and model rules formally initialize from the real nonempty decoder");
  }
  auto invalid=*loaded;
  invalid.pipeline.geometry.catalog.definitions.front().pnp_object_points[1].id=0;
  check(!runtime::validate_runtime_config(invalid,detector.roi_capabilities()).empty(),
    "real geometry validator rejects duplicate physical IDs");
  invalid=*loaded;invalid.initialization.model_rules.front().model.armor_count=5;
  check(!runtime::validate_runtime_config(invalid,detector.roi_capabilities()).empty(),
    "real initialization validator rejects unsupported model count");
  std::filesystem::remove(file);std::filesystem::remove(backend_config);
  std::printf("%d checks, %d failures\n",g_checks,g_failures);
  return g_failures ? 1:0;
}
