#define main fixture_main
#include "tests/predictive_roi/implementation/m05/m05_track_frame_transaction.cpp"
#undef main
#include "tasks/auto_aim/core/time_alignment.hpp"
#include "tasks/auto_aim/roi/pipeline.hpp"
#include "tasks/auto_aim/runtime/frame_processor.hpp"
#include <algorithm>
#include <filesystem>
#include <fstream>
#include <limits>
#include <unistd.h>
#include <yaml-cpp/yaml.h>
#include "tools/math_tools.hpp"
using namespace auto_aim;
auto_aim::roi::BackendCapabilities round_supported_backend() {
  auto_aim::roi::BackendCapabilities cap; cap.yolo_name="yolov5";
  cap.network_size={640,640};cap.contextual_crop_supported=true;
  cap.definition={"synthetic_weights_v1","synthetic_corners_tl_tr_bl_br_v1"};
  return cap;
}
int main() {
 const std::string root=M05_REPOSITORY_ROOT;
 Solver solver(root+"/configs/standard3.yaml");
 auto geometry=make_context();auto frame=make_frame(1,1000);
 frame.pose.image_reference_time=frame.timing.image_time;
 frame.timing.clock_mapping_key="test-calibration";
 auto corners=solver.reproject_armor(Eigen::Vector3d(6,0,0),kPi,ArmorType::small,ArmorName::three);
 {
   core::FramePolicy policy; policy.observation_time_policy=core::TimePolicy::require_verified;
   frame.pose.quality=core::PoseQuality::bounded;
   auto e=core::evaluate_frame(frame,{},policy,frame.timing.image_time);
   std::printf("BOUNDED strict update=%d crop=%d\n",e.allow_state_update,e.allow_predictive_crop);
   check(!e.allow_state_update,"require_verified must reject merely bounded pose");
   frame.pose.quality=core::PoseQuality::verified;
   frame.pose.image_reference_time=frame.timing.image_time-std::chrono::milliseconds(16);
   policy.max_pose_age=core::Seconds{.02};
   e=core::evaluate_frame(frame,{},policy,frame.timing.image_time);
   std::printf("WRONG_POSE_TIME update=%d crop=%d\n",e.allow_state_update,e.allow_predictive_crop);
   check(!e.allow_state_update,"previous frame pose must not be used as this frame aligned pose");
   frame.pose.image_reference_time=frame.timing.image_time;
 }
 {
   Tracker tracker(root+"/configs/standard3.yaml",solver);
   std::list<Armor> a{make_armor(1,corners)};auto ev=make_evidence(frame.key,1,corners);
   auto first=tracker.track_frame(a,frame,full_eligibility(),ev,make_association_config(),geometry,make_initialization_config(),{},identity_transform(frame.key));
   auto missframe=make_frame(2,1016);a.clear();ev.detections.clear();ev.key=missframe.key;
   auto miss=tracker.track_frame(a,missframe,full_eligibility(),ev,make_association_config(),geometry,make_initialization_config(),{},identity_transform(missframe.key));
   auto cfg=*runtime::load_runtime_config(root+"/configs/predictive_roi.review.yaml");
   cfg.pipeline.geometry=geometry;cfg.pipeline.roi.enabled=true;
   roi::SchedulerState scheduler;scheduler.last_processed=missframe.key;scheduler.last_global_search_time=frame.timing.image_time;scheduler.last_accepted_observation_time=frame.timing.image_time;
   auto next=make_frame(3,1032);
   auto prepared=roi::prepare_frame(next,full_eligibility(),tracker,solver,scheduler,cfg.pipeline,{});
   std::printf("LOST_ROI state=%s mode=%d reason=%d snapshot=%d bounds=%d\n",tracker.state().c_str(),(int)prepared.plan.mode,(int)prepared.plan.reason,(int)prepared.snapshot.estimate.has_value(),(int)prepared.bounds.crop.has_value());
   check(tracker.state()=="lost" && prepared.plan.mode!=roi::DetectionMode::predicted_roi,"lost tracker must search full image even before sustained-miss timeout");
 }
 {
   std::list<Armor> a{make_armor(1,corners)};auto ev=make_evidence(frame.key,1,corners);
   for(int i=0;i<4;++i) ev.detections[0].physical_points.push_back({(core::GeometryPointId)i,ev.detections[0].geometry.corners[i],true,{}});
   auto batch=observation::build_observation_batch(a,ev,frame);
   auto poses=solver.solve_observations_checked(*batch.batch,geometry);
   auto best=observation::select_initial_observation(*batch.batch,poses,make_association_config());
   auto shuffled=geometry;
   std::reverse(shuffled.catalog.definitions[0].pnp_object_points.begin(),shuffled.catalog.definitions[0].pnp_object_points.end());
   auto p2=solver.solve_observations_checked(*batch.batch,shuffled);
   auto b2=observation::select_initial_observation(*batch.batch,p2,make_association_config());
   std::printf("POINT_ID_REORDER best=%d changed=%d yaw1=%g yaw2=%g reproj1=%g reproj2=%g\n",(int)best.has_value(),(int)b2.has_value(),best?best->measurement[3]:0,b2?b2->measurement[3]:0,best?best->reprojection_error_px:0,b2?b2->reprojection_error_px:0);
   check(!b2 || (best && std::abs(tools::limit_rad(best->measurement[3]-b2->measurement[3]))<1e-6),"reordered physical IDs must be honored or explicitly rejected, never silently yield a different pose");
   auto corrupted=*batch.batch;
   for(auto &p:corrupted.observations[0].physical_points) {p.id=99;p.valid=false;}
   auto invalid=solver.solve_observations_checked(corrupted,geometry);
   std::printf("INVALID_PHYSICAL_IDS hypotheses=%zu rejected=%zu\n",invalid.hypotheses.size(),invalid.rejected.size());
   check(invalid.hypotheses.empty(),"invalid/duplicate physical IDs cannot authorize PnP");
 }

 // Frame/pose binding is independent of age and of detection eligibility.
 {
   auto f=make_frame(1,1000);f.pose.image_reference_time=f.timing.image_time;
   f.timing.clock_mapping_key="synthetic";f.pose.time_error_bound=core::Seconds{.001};
   core::FramePolicy policy;policy.max_pose_age=core::Seconds{.020};policy.max_alignment_error=core::Seconds{.005};
   auto e=core::evaluate_frame(f,{},policy,f.timing.image_time);
   check(e.allow_detection && e.allow_state_update && e.allow_predictive_crop,"verified pose exactly bound to this image is usable");
   for(int offset:{-16,16}) {
     auto changed=f;changed.pose.image_reference_time+=std::chrono::milliseconds(offset);
     auto bad=core::evaluate_frame(changed,{},policy,f.timing.image_time);
     check(bad.allow_detection && !bad.allow_state_update && !bad.allow_predictive_crop &&
       bad.update_issue==core::FrameIssue::unverified_alignment,"past/future pose binding cannot borrow this frame permission, detection remains available");
   }
   f.pose.quality=core::PoseQuality::bounded;
   e=core::evaluate_frame(f,{},policy,f.timing.image_time);
   check(e.allow_detection && !e.allow_state_update && !e.allow_predictive_crop,"strict policy refuses bounded pose without losing full image detection");
   policy.observation_time_policy=core::TimePolicy::bounded_receive_time_compatibility;
   e=core::evaluate_frame(f,{},policy,f.timing.image_time);
   check(e.allow_state_update && !e.allow_predictive_crop,"compatible observation policy does not implicitly relax strict crop policy");
   policy.crop_time_policy=core::TimePolicy::bounded_receive_time_compatibility;
   e=core::evaluate_frame(f,{},policy,f.timing.image_time);
   check(e.allow_state_update && e.allow_predictive_crop,"explicit compatibility permits aligned bounded pose within the error limit");
 }
 // Both object and image feature containers may reorder, without changing meaning.
 {
   std::list<Armor> armor{make_armor(1,corners)};auto ev=make_evidence(frame.key,1,corners);
   for(int i=0;i<4;++i)ev.detections[0].physical_points.push_back({static_cast<core::GeometryPointId>(i),ev.detections[0].geometry.corners[i],true,{}});
   auto batch=*observation::build_observation_batch(armor,ev,frame).batch;
   auto original=solver.solve_observations_checked(batch,geometry);
   auto best=observation::select_initial_observation(batch,original,make_association_config());
   check(best.has_value(),"valid explicit physical feature fixture solves");
   auto reordered=geometry;std::reverse(reordered.catalog.definitions[0].pnp_object_points.begin(),reordered.catalog.definitions[0].pnp_object_points.end());
   std::reverse(batch.observations[0].physical_points.begin(),batch.observations[0].physical_points.end());
   for(auto & p:batch.observations[0].geometry.corners)p.x+=200; // prove explicit ID points, not fallback corners, are used
   auto reordered_poses=solver.solve_observations_checked(batch,reordered);
   auto selected=observation::select_initial_observation(batch,reordered_poses,make_association_config());
   check(best && selected && std::abs(tools::limit_rad(best->measurement[3]-selected->measurement[3]))<1e-6 &&
     std::abs(best->measurement[2]-selected->measurement[2])<1e-6,
     "independent storage reorder and changed legacy corners cannot alter ID-bound explicit PnP pose");
   check(core::validate_geometry_catalog(reordered).empty(),"startup accepts reordered known-ID assets");
   for(int corruption=0;corruption<5;++corruption){auto invalid=batch;auto & points=invalid.observations[0].physical_points;
     if(corruption==0)points[0].id=points[1].id;
     if(corruption==1)points[0].valid=false;
     if(corruption==2)points.pop_back();
     if(corruption==3)points.push_back({4,{10,10},true,{}});
     if(corruption==4)points[0].position.x=std::numeric_limits<double>::quiet_NaN();
     const auto result=solver.solve_observations_checked(invalid,geometry);
     check(result.hypotheses.empty() && !result.rejected.empty() &&
       result.rejected[0].reason==observation::Rejection::unknown_point_correspondence,
       "duplicate, invalid, missing, extra or nonfinite image physical points reject without a corners fallback");
   }
   auto legacy=batch;legacy.observations[0].physical_points.clear();legacy.observations[0].geometry.corners=ev.detections[0].geometry.corners;
   auto fallback=solver.solve_observations_checked(legacy,reordered);
   check(!fallback.hypotheses.empty(),"declared fixed-four-corner adapter joins known IDs even when object storage is reordered");
   auto unknown=geometry;unknown.catalog.definitions[0].pnp_object_points[0].id=99;
   check(solver.solve_observations_checked(legacy,unknown).hypotheses.empty(),
     "unknown object ID is rejected by the checked four-point adapter");

   // Use the real YAML parser and startup validator for unsupported IDs too.
   auto yaml=YAML::LoadFile(root+"/configs/predictive_roi.review.yaml");
   yaml["association"]["max_reprojection_error_px"]=4.;
   yaml["geometry"]["catalog_revision"]=geometry.catalog.revision;
   YAML::Node asset;asset["definition_key"]="synthetic_small_v1";asset["evidence"]="confirmed";
   asset["evidence_key"]="synthetic_only";asset["feature_kind"]="rigid_panel_corners";
   asset["weights_key"]="synthetic_weights_v1";asset["keypoint_definition_key"]="synthetic_corners_tl_tr_bl_br_v1";
   asset["class_mapping_key"]="armor_properties_v1";asset["rigid_frame_key"]="armor_rigid_v1";
   asset["armor_name"]="three";asset["armor_type"]="small";asset["pitch_rad"]=.2617993878;
   for(const auto & point:geometry.catalog.definitions[0].pnp_object_points){YAML::Node node;node["id"]=point.id;
     for(double v:point.position_armor_m)node["position_m"].push_back(v);asset["pnp_object_points"].push_back(node);}
   yaml["geometry"]["definitions"].push_back(asset);
   const auto file=std::filesystem::path(root)/"build"/("round4-"+std::to_string(getpid())+".yaml");
   {std::ofstream f(file);f<<yaml;}
   auto config=runtime::load_runtime_config(file.string());
   check(runtime::validate_runtime_config(*config,round_supported_backend()).empty(),"real YAML startup accepts known fixed-four physical IDs");
   yaml["geometry"]["definitions"][0]["pnp_object_points"][0]["id"]=99;
   {std::ofstream f(file);f<<yaml;}
   config=runtime::load_runtime_config(file.string());
   check(!runtime::validate_runtime_config(*config,round_supported_backend()).empty(),"real YAML startup refuses unsupported physical correspondence");
   std::filesystem::remove(file);
 }
 // Real tracking and short temp_lost still have usable ROI; lost never does.
 {
   Tracker tracker(root+"/configs/standard3.yaml",solver);
   for(int i=1;i<=8;++i){auto f=make_frame(i,1000+i*16);std::list<Armor>a{make_armor(i,corners)};auto ev=make_evidence(f.key,i,corners);
     const auto result=tracker.track_frame(a,f,full_eligibility(),ev,make_association_config(),geometry,make_initialization_config(),{},identity_transform(f.key));
     check(result.commit.state_written && result.found_this_frame,"tracking positive fixture consumes real PnP measurements");}
   check(tracker.state()=="tracking","successive real measurements reach tracking state");
   auto config=*runtime::load_runtime_config(root+"/configs/predictive_roi.review.yaml");
   config.pipeline.geometry=geometry;config.pipeline.roi.enabled=true;
   roi::SchedulerState scheduler;scheduler.last_processed=core::FrameKey{1,8};
   scheduler.last_global_search_time=make_frame(8,1128).timing.image_time;
   scheduler.last_accepted_observation_time=scheduler.last_global_search_time;
   auto next=make_frame(9,1144);
   auto prepared=roi::prepare_frame(next,full_eligibility(),tracker,solver,scheduler,config.pipeline,{});
   check(prepared.plan.mode==roi::DetectionMode::predicted_roi,"normal tracking retains predicted ROI positive case");
   auto ev=make_evidence(next.key,9,corners);ev.detections.clear();std::list<Armor> empty;
   tracker.track_frame(empty,next,full_eligibility(),ev,make_association_config(),geometry,make_initialization_config(),{},identity_transform(next.key));
   check(tracker.state()=="temp_lost","short miss from tracking enters temp_lost");
   scheduler.last_processed=next.key;next=make_frame(10,1160);
   prepared=roi::prepare_frame(next,full_eligibility(),tracker,solver,scheduler,config.pipeline,{});
   check(prepared.plan.mode==roi::DetectionMode::predicted_roi,"allowed short temp_lost retains predicted ROI positive case");
   auto lost=*prepared.snapshot.estimate;lost.tracker_state="lost";
   check(!roi::predict_to_frame(lost,next,full_eligibility(),geometry,config.pipeline.roi).estimate,"direct ROI prediction refuses lost snapshot");
   roi::SnapshotResult lost_snapshot;lost_snapshot.estimate=lost;lost_snapshot.reason=core::EstimateFailure::none;
   roi::RoiBoundsResult bounds;bounds.crop=core::CropRect{0,0,640,640};bounds.reason=roi::Reason::none;
   auto plan=roi::choose_detection_plan(core::ExecutionProfile::corrected_baseline,next,full_eligibility(),lost_snapshot,bounds,scheduler,config.pipeline.roi);
   check(plan.mode==roi::DetectionMode::full_search && plan.reason==roi::Reason::tracker_not_stable,
     "scheduler independently blocks a lost snapshot even with usable precomputed bounds");
 }
 std::printf("round4: %d checks %d failures\n",g_checks,g_failures);
 return g_failures?1:0;
}
