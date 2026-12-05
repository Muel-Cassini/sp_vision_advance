#define main fixture_main
#include "tests/predictive_roi/implementation/m05/m05_track_frame_transaction.cpp"
#undef main
#include "tasks/auto_aim/core/time_alignment.hpp"
#include "io/pose_history.hpp"
#include "tasks/auto_aim/runtime/frame_processor.hpp"
#include <algorithm>
#include <limits>
#include "tools/math_tools.hpp"
namespace auto_aim {
struct TargetTransactionProbe {
  static core::CommitReceipt measure(Target & t, const core::FrameCommitContext & tx,
    const core::EstimateSnapshot & p, const observation::AcceptedObservationBatch & batch) {
    return t.commit_associated_frame(tx,p,batch);
  }
};
}
using namespace auto_aim;
int main() {
 const std::string root=M05_REPOSITORY_ROOT;
 Solver solver(root+"/configs/standard3.yaml");
 auto geometry=make_context();auto frame=make_frame(1,1000);
 frame.pose.image_reference_time=frame.timing.image_time;
 frame.timing.clock_mapping_key="synthetic-calibration";
 auto corners=solver.reproject_armor(Eigen::Vector3d(6,0,0),kPi,ArmorType::small,ArmorName::three);
 {
   core::TimingCalibration cal; cal.evidence_key="synthetic-calibration";
   cal.camera_receive_minus_exposure=core::Seconds{0}; cal.imu_receive_minus_sample=core::Seconds{.003};
   cal.image_time_error_bound=core::Seconds{.001}; cal.imu_time_error_bound=core::Seconds{.001};
   auto f=frame; f.timing=core::make_frame_timing(frame.timing.image_time,frame.timing.image_time,core::TimestampMeaning::host_sdk_return,cal);
   auto query=*core::make_imu_query(f.timing,cal,core::TimePolicy::require_verified);
   io::ImuAlignment alignment; alignment.q=Eigen::Quaterniond::Identity(); alignment.bracketed=true;
   alignment.requested_time=query.imu_host_query_time-std::chrono::milliseconds(100);
   alignment.host_receive_before=alignment.requested_time-std::chrono::milliseconds(1);
   alignment.host_receive_after=alignment.requested_time+std::chrono::milliseconds(1);
   f.pose=core::make_aligned_pose(&alignment,query,cal);
   core::FramePolicy policy; policy.max_pose_age=core::Seconds{.02}; policy.max_alignment_error=core::Seconds{.003};
   auto e=core::evaluate_frame(f,{},policy,f.timing.image_time);
   std::printf("WRONG_IMU_QUERY quality=%d update=%d crop=%d\n",int(f.pose.quality),e.allow_state_update,e.allow_predictive_crop);
   check(!e.allow_state_update && !e.allow_predictive_crop,"pose from different IMU request must not be rebound as verified at current image time");
   io::TimedImuSample a,b; a.q_wxyz={1,0,0,0}; b.q_wxyz={1,0,0,0};
   a.host_receive_time=query.imu_host_query_time-std::chrono::milliseconds(500);
   b.host_receive_time=query.imu_host_query_time+std::chrono::milliseconds(1);
   auto gapped=io::interpolate_pose(a,b,query.imu_host_query_time);
   f.pose=core::make_aligned_pose(&*gapped,query,cal);
   e=core::evaluate_frame(f,{},policy,f.timing.image_time+std::chrono::milliseconds(5));
   std::printf("IMU_GAP quality=%d update=%d crop=%d\n",int(f.pose.quality),e.allow_state_update,e.allow_predictive_crop);
   check(!e.allow_state_update && !e.allow_predictive_crop,"500ms IMU dropout exceeds 20ms pose age and must not become verified by interpolation alone");
 }
 {
   Tracker tracker(root+"/configs/standard3.yaml",solver);
   auto init=make_initialization_config();
   core::StateCovariance p0{};for (int i=0;i<11;++i)p0[i][i]=1e-6;p0[8][8]=100;
   init.model_rules[0].initial_covariance=p0;
   std::list<Armor> a{make_armor(1,corners)};auto ev=make_evidence(frame.key,1,corners);
   auto first=tracker.track_frame(a,frame,full_eligibility(),ev,make_association_config(),geometry,init,{},identity_transform(frame.key));
   check(first.commit.state_written,"valid high-radius-uncertainty fixture initializes");
   auto second_frame=make_frame(2,1016);
   auto moved=solver.reproject_armor(Eigen::Vector3d(5.4,0,0),kPi,ArmorType::small,ArmorName::three);
   a={make_armor(2,moved)}; ev=make_evidence(second_frame.key,2,moved);
   auto predicted=*core::propagate_estimate(*first.estimate,second_frame.timing.image_time).estimate;
   auto batch=*observation::build_observation_batch(a,ev,second_frame).batch;
   auto poses=solver.solve_observations_checked(batch,geometry);
   auto accepted=observation::associate_frame(predicted,batch,poses,make_association_config(),{},{});
   auto candidate=observation::apply_accepted_observations(predicted,accepted);
   std::printf("CANDIDATE_RADIUS r=%g validation=%d\n",candidate.posterior?candidate.posterior->mean.radius_m():0,candidate.posterior?int(core::validate_estimate(*candidate.posterior)):-1);
   const auto before=*tracker.estimator_snapshot(frame.calibration_key,geometry).estimate;
   auto second=tracker.track_frame(a,second_frame,full_eligibility(),ev,make_association_config(),geometry,init,{},identity_transform(second_frame.key));
   std::printf("INVALID_POSTERIOR written=%d failure=%d found=%d estimate=%d nis=%g\n",second.commit.state_written,int(second.commit.failure),second.found_this_frame,int(second.estimate.has_value()),second.prior_innovations.empty()?-1:second.prior_innovations[0].nis);
   check(!(second.commit.state_written && second.commit.kind==core::CommitKind::measurement),"measurement yielding invalid radius must fail atomically, not commit and refresh observation time");
   const auto after=*tracker.estimator_snapshot(frame.calibration_key,geometry).estimate;
   check(!second.commit.state_written && !second.found_this_frame && second.commit.consumed_observation_ids.empty() &&
     before.mean.values==after.mean.values && before.covariance==after.covariance && before.state_time==after.state_time &&
     before.state_revision==after.state_revision && before.target_generation==after.target_generation &&
     before.last_accepted_observation_time==after.last_accepted_observation_time,
     "invalid posterior rejection leaves all formal state, revision and observation metadata unchanged");
   // Inject a finite but indefinite covariance into the pure candidate path.
   // The untouched legal Target still must reject it at the commit boundary.
   auto target=first.targets->front();auto poisoned=predicted;
   poisoned.covariance[10][10]=-1;
   auto covariance_batch=accepted;
   for(auto & match:covariance_batch.matches){
     auto plate=core::enumerate_model_armors(predicted)[match.model_index];
     Eigen::Vector3d xyz(plate.center_world_m.data());const auto ypd=tools::xyz2ypd(xyz);
     match.pose.measurement={ypd[0],ypd[1],ypd[2],plate.yaw_rad};
   }
   auto invalid_covariance=observation::apply_accepted_observations(poisoned,covariance_batch);
   check(invalid_covariance.posterior && invalid_covariance.posterior->mean.radius_m()>0 &&
     core::validate_estimate(*invalid_covariance.posterior)==core::EstimateFailure::invalid_covariance,
     "finite covariance regression really produces an invalid posterior");
   core::FrameCommitContext tx;tx.key=second_frame.key;tx.image_time=second_frame.timing.image_time;
   tx.kind=core::CommitKind::measurement;tx.expected=target.commit_cursor();tx.calibration_key=frame.calibration_key;
   tx.geometry_catalog_revision=geometry.catalog.revision;
   const auto original=*target.kinematic_snapshot().estimate;
   const auto refused=TargetTransactionProbe::measure(target,tx,poisoned,covariance_batch);
   const auto preserved=*target.kinematic_snapshot().estimate;
   check(!refused.state_written && refused.consumed_observation_ids.empty() &&
     preserved.mean.values==original.mean.values && preserved.covariance==original.covariance &&
     preserved.state_revision==original.state_revision && preserved.last_accepted_observation_time==original.last_accepted_observation_time,
     "invalid covariance cannot write or renew any part of a legal Target");
 }
 {
   auto far_corners=solver.reproject_armor(Eigen::Vector3d(6,1,0),kPi,ArmorType::small,ArmorName::four);
   auto high_corners=corners; high_corners[0].x+=.4f;
   auto g=geometry;auto low_geometry=g.catalog.definitions[0];low_geometry.definition_key="synthetic_four";low_geometry.armor_name="four";g.catalog.definitions.push_back(low_geometry);
   auto init=make_initialization_config();auto low_rule=init.model_rules[0];low_rule.model.armor_name="four";low_rule.model.geometry=low_geometry;init.model_rules.push_back(low_rule);
   auto high=make_armor(1,high_corners);high.priority=ArmorPriority::first;
   auto low=make_armor(2,far_corners);low.name=ArmorName::four;low.class_id=13;low.priority=ArmorPriority::fifth;
   std::list<Armor> a{high,low};auto ev=make_evidence(frame.key,1,high_corners);auto lev=make_evidence(frame.key,2,far_corners).detections[0];lev.classes.class_id=13;lev.classes.number_id=4;ev.detections.push_back(lev);
   Tracker tracker(root+"/configs/standard3.yaml",solver);
   auto first=tracker.track_frame(a,frame,full_eligibility(),ev,make_association_config(),g,init,{},identity_transform(frame.key));
   std::printf("PRIORITY written=%d name=%s consumed=%llu\n",first.commit.state_written,first.estimate?first.estimate->model.armor_name.c_str():"none",first.commit.consumed_observation_ids.empty()?0:first.commit.consumed_observation_ids[0]);
   check(first.estimate && first.estimate->model.armor_name=="three","initialization must preserve business target priority before choosing PnP hypothesis");
   Tracker partial_tracker(root+"/configs/standard3.yaml",solver);
   init.model_rules.resize(1); // three has a complete model, four only has physical geometry
   a={high,low};
   auto partial=partial_tracker.track_frame(a,frame,full_eligibility(),ev,make_association_config(),g,init,{},identity_transform(frame.key));
   std::printf("PARTIAL_MODEL written=%d found=%d estimate=%d\n",partial.commit.state_written,partial.found_this_frame,int(partial.estimate.has_value()));
   check(partial.commit.state_written && partial.estimate && partial.estimate->model.armor_name=="three","candidate lacking an initialization model must not block a different fully initializable candidate");
   check(std::any_of(partial.rejected_observations.begin(),partial.rejected_observations.end(),[](const auto & rejected){return rejected.observation_id==2;}),
     "missing initialization rule has a visible rejection reason");
   auto unavailable_high=low;unavailable_high.priority=ArmorPriority::first;
   auto complete_low=high;complete_low.priority=ArmorPriority::fifth;
   Tracker eligible_first(root+"/configs/standard3.yaml",solver);a={unavailable_high,complete_low};
   auto filtered=eligible_first.track_frame(a,frame,full_eligibility(),ev,make_association_config(),g,init,{},identity_transform(frame.key));
   check(filtered.commit.state_written && filtered.estimate && filtered.estimate->model.armor_name=="three",
     "even a higher-priority missing-model candidate cannot block a complete lower-priority candidate");
   // Same business priority: image center, not confidence or reprojection, wins.
   low.priority=high.priority;
   Tracker equal_priority(root+"/configs/standard3.yaml",solver);a={high,low};
   auto equal=equal_priority.track_frame(a,frame,full_eligibility(),ev,make_association_config(),g,init,{},identity_transform(frame.key));
   check(equal.estimate && equal.estimate->model.armor_name=="three","same-priority center choice retains the complete model");
   // Complete both rules, so failure cannot be explained by rule filtering.
   init.model_rules.push_back(low_rule);Tracker center_choice(root+"/configs/standard3.yaml",solver);a={low,high};
   auto centered=center_choice.track_frame(a,frame,full_eligibility(),ev,make_association_config(),g,init,{},identity_transform(frame.key));
   const double dc_high=cv::norm(high.center-cv::Point2f(frame.original_size.width/2.f,frame.original_size.height/2.f));
   const double dc_low=cv::norm(low.center-cv::Point2f(frame.original_size.width/2.f,frame.original_size.height/2.f));
   check(centered.estimate && centered.estimate->model.armor_name==(dc_high<dc_low?"three":"four"),
     "same priority selects actual image-center distance regardless of detection order and PnP error");
 }
 {
   auto config=*runtime::load_runtime_config(root+"/configs/predictive_roi.review.yaml");
   config.pipeline.association.max_reprojection_error_px=4;
   roi::BackendCapabilities unsupported; unsupported.yolo_name="unsupported";
   auto issues=runtime::validate_runtime_config(config,unsupported);
   std::printf("UNSUPPORTED_CORRECTED_FULL issues=%zu\n",issues.size());
   check(!issues.empty(),"corrected full-frame profile must reject a backend that cannot execute detect_frame even with ROI disabled");
 }

 // Actual IMU evidence: only the matching request and a permitted sample gap qualify.
 {
   core::TimingCalibration cal;cal.evidence_key="synthetic";cal.camera_receive_minus_exposure=core::Seconds{0};
   cal.imu_receive_minus_sample=core::Seconds{.003};cal.image_time_error_bound=core::Seconds{.001};cal.imu_time_error_bound=core::Seconds{.001};
   auto f=frame;f.timing=core::make_frame_timing(frame.timing.image_time,frame.timing.image_time,core::TimestampMeaning::host_sdk_return,cal);
   auto query=*core::make_imu_query(f.timing,cal,core::TimePolicy::require_verified);
   io::TimedImuSample a,b;a.q_wxyz={1,0,0,0};b.q_wxyz={1,0,0,0};
   a.host_receive_time=query.imu_host_query_time-std::chrono::milliseconds(1);
   b.host_receive_time=query.imu_host_query_time+std::chrono::milliseconds(1);
   auto valid=*io::interpolate_pose(a,b,query.imu_host_query_time);
   core::FramePolicy policy;policy.max_pose_age=core::Seconds{.02};policy.max_alignment_error=core::Seconds{.003};
   policy.max_imu_sample_age=core::Seconds{.005};policy.max_imu_interpolation_span=core::Seconds{.004};
   f.pose=core::make_aligned_pose(&valid,query,cal);
   auto eligibility=core::evaluate_frame(f,{},policy,f.timing.image_time);
   check(f.pose.quality==core::PoseQuality::verified && eligibility.allow_state_update && eligibility.allow_predictive_crop,
     "matching real short-span interpolation is verified and qualifies");
   for(int problem=0;problem<3;++problem){auto bad=valid;
     if(problem==0)bad.requested_time-=std::chrono::milliseconds(1);
     if(problem==1)std::swap(bad.host_receive_before,bad.host_receive_after);
     if(problem==2)bad.host_receive_after=query.imu_host_query_time-std::chrono::microseconds(1);
     auto pose=core::make_aligned_pose(&bad,query,cal);
     check(pose.quality==core::PoseQuality::unavailable,"wrong request, reverse interval and nonbracketing interval cannot be relabelled verified");}
   auto wider=valid;wider.host_receive_before-=std::chrono::milliseconds(2);wider.host_receive_after+=std::chrono::milliseconds(2);
   f.pose=core::make_aligned_pose(&wider,query,cal);
   eligibility=core::evaluate_frame(f,{},policy,f.timing.image_time);
   check(eligibility.allow_detection && !eligibility.allow_state_update && !eligibility.allow_predictive_crop,
     "explicit interpolation-span limit rejects a wide gap independently of sample age");
   policy.max_imu_interpolation_span=core::Seconds{.010};
   eligibility=core::evaluate_frame(f,{},policy,f.timing.image_time);
   check(eligibility.allow_state_update && eligibility.allow_predictive_crop,"explicit permitted span remains a valid positive case");
 }
 // Production runtime validation covers C and R, including empty/unsupported assets.
 {
   auto cfg=*runtime::load_runtime_config(root+"/configs/predictive_roi.review.yaml");cfg.pipeline.association.max_reprojection_error_px=4;
   roi::BackendCapabilities good;good.yolo_name="yolov5";good.contextual_crop_supported=true;good.network_size={640,640};
   good.definition={"synthetic_weights_v1","synthetic_corners_tl_tr_bl_br_v1"};
   for(bool roi_enabled:{false,true}){cfg.pipeline.roi.enabled=roi_enabled;
     check(runtime::validate_runtime_config(cfg,good).empty(),"complete detect_frame capability starts both C and R");
     for(int defect=0;defect<5;++defect){auto bad=good;
       if(defect==0){bad.yolo_name="unsupported";bad.contextual_crop_supported=false;}
       if(defect==1)bad.network_size={320,320};
       if(defect==2)bad.definition.weights_key.clear();
       if(defect==3)bad.definition.keypoint_definition_key.clear();
       if(defect==4)bad.contextual_crop_supported=false;
       check(!runtime::validate_runtime_config(cfg,bad).empty(),"runtime startup rejects incomplete backend for both C and R");}
   }
   cfg.pipeline.profile=core::ExecutionProfile::upstream_reference;cfg.pipeline.roi.enabled=false;
   check(runtime::validate_runtime_config(cfg,{}).empty(),"U with new features disabled retains its own backend contract");
 }
 std::printf("round5: %d checks %d failures\n",g_checks,g_failures);
 return g_failures?1:0;
}
