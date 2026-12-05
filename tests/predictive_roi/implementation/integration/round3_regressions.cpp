#define main original_m05_main
#include "tests/predictive_roi/implementation/m05/m05_track_frame_transaction.cpp"
#undef main
#include "tasks/auto_aim/runtime/frame_processor.hpp"
#include "tasks/auto_aim/roi/scheduler.hpp"
#include "tasks/auto_aim/aimer.hpp"
#include "tools/math_tools.hpp"
#include <fstream>
#include <limits>
#include <filesystem>
#include <unistd.h>
namespace auto_aim {
struct TargetTransactionProbe {
 static core::CommitReceipt initialize(Target & t, const observation::InitializationCandidate & c) {return t.commit_initial_estimate(c);}
 static core::CommitReceipt measure(Target & t, const core::FrameCommitContext & c, const core::EstimateSnapshot & p, const observation::AcceptedObservationBatch & b) {return t.commit_associated_frame(c,p,b);}
};
}
auto_aim::roi::BackendCapabilities round_supported_backend() {
  auto_aim::roi::BackendCapabilities cap; cap.yolo_name="yolov5";
  cap.network_size={640,640};cap.contextual_crop_supported=true;
  cap.definition={"synthetic_weights_v1","synthetic_corners_tl_tr_bl_br_v1"};
  return cap;
}
int main() {
 using namespace auto_aim;
 const std::string root=M05_REPOSITORY_ROOT;
 const auto scratch=std::filesystem::path(root)/"build"/("round3-"+std::to_string(getpid()));
 std::filesystem::create_directories(scratch);
 Solver solver(root+"/configs/standard3.yaml");
 {
  roi::BackendCapabilities cap;cap.yolo_name="yolov5";cap.network_size={640,640};cap.contextual_crop_supported=true;cap.legacy_lightbar_refinement_supported=true;cap.definition={"assets/yolov5.xml","yolov5_four_keypoints_v1"};
  for(const std::string name:{"sentry.yaml","standard3.yaml"}){
   try {auto cfg=runtime::load_runtime_config(root+"/configs/"+name);auto issues=runtime::validate_runtime_config(*cfg,cap);printf("SHIPPED %s startup_issues=%zu\n",name.c_str(),issues.size());for(const auto& i:issues)printf("  %s: %s\n",i.field.c_str(),i.message.c_str());check(issues.empty(),"shipped upstream config must pass runtime startup");}
   catch(const std::exception &e){printf("SHIPPED %s exception=%s\n",name.c_str(),e.what());check(false,"shipped upstream config must load");}
  }
 }
 const auto geometry=make_context();
 const auto corners=solver.reproject_armor(Eigen::Vector3d(6,0,0),kPi,ArmorType::small,ArmorName::three);
 auto frame=make_frame(1,1000);
 {
   Tracker tracker(root+"/configs/standard3.yaml",solver);
   std::list<Armor> armors{make_armor(11,corners)};
   auto ev=make_evidence(frame.key,11,corners);ev.detections.push_back(ev.detections.front());
   auto batch=observation::build_observation_batch(armors,ev,frame);
   auto result=tracker.track_frame(armors,frame,full_eligibility(),ev,make_association_config(),geometry,make_initialization_config(),{},identity_transform(frame.key));
   printf("DUPLICATE: builder_rejected=%zu batch_observations=%zu state_written=%d found=%d\n",batch.rejected.size(),batch.batch->observations.size(),result.commit.state_written,result.found_this_frame);
   check(!result.commit.state_written,"duplicate evidence ID must not authorize initialization");
 }
 {
   auto cfg=*runtime::load_runtime_config(root+"/configs/predictive_roi.review.yaml");
   cfg.pipeline.association.max_reprojection_error_px=4.;cfg.pipeline.association.nis_upper_probability=.975;
   roi::BackendCapabilities cap;cap.yolo_name="yolov5";cap.network_size={640,640};cap.contextual_crop_supported=true;cap.definition={"synthetic_weights_v1","synthetic_corners_tl_tr_bl_br_v1"};
   auto issues=runtime::validate_runtime_config(cfg,cap);
   observation::Measurement4 residual{};observation::MeasurementJacobian H{};core::StateCovariance P{};observation::Covariance4 R{};for(int i=0;i<4;++i)R[i][i]=1;
   auto stats=observation::evaluate_prior_innovation(residual,H,P,R,cfg.pipeline.association);
   printf("PROBABILITY: startup_issues=%zu zero_residual_stats=%d\n",issues.size(),(int)stats.has_value());
   check(!issues.empty() || (stats && stats->accepted),"accepted probability .975 must accept zero innovation or fail at startup");
   Tracker tracker(root+"/configs/standard3.yaml",solver);
   auto assoc=make_association_config();assoc.nis_upper_probability=.975;
   for(int i=1;i<=2;++i){auto f=make_frame(i,1000+16*i);std::list<Armor> a{make_armor(10+i,corners)};auto ev=make_evidence(f.key,10+i,corners);auto r=tracker.track_frame(a,f,full_eligibility(),ev,assoc,geometry,make_initialization_config(),{},identity_transform(f.key));printf("  .975 frame=%d kind=%d found=%d\n",i,(int)r.commit.kind,r.found_this_frame);}
 }
 {
   roi::SchedulerState old;old.last_processed=core::FrameKey{1,1};old.last_global_search_time=frame.timing.image_time;
   roi::FrameFeedback fb;fb.key={1,2};fb.image_time=frame.timing.image_time+std::chrono::milliseconds(16);fb.inference_count=1;fb.localizer_inference_count=1;fb.executed_mode=roi::DetectionMode::periodic_full;
   roi::RoiConfig rc;rc.enabled=true;
   auto update=roi::update_scheduler(old,fb,rc);
   printf("LOCALIZER: scheduler_reason=%d last_frame=%llu\n",(int)update.reason,(unsigned long long)update.state.last_processed->frame_id);
   check(update.reason==roi::Reason::none && update.state.last_processed->frame_id==2,"budgeted localizer inference must not discard main scheduler history");
 }
 {
   for(int mode=0;mode<2;++mode){
     auto file=(scratch/("aimer"+std::to_string(mode)+".yaml")).string();
     {std::ofstream o(file);o<<"yaw_offset: 0\npitch_offset: 0\ncomming_angle: 60\nleaving_angle: 30\nhigh_speed_delay_time: "<<(mode?0.0:0.2)<<"\nlow_speed_delay_time: 0\ndecision_speed: 5\n";}
   }
   Target target(6,8,.35,0.1);target.name=ArmorName::three;
   double selected[2]{};
   for(int mode=0;mode<2;++mode){ Aimer a((scratch/("aimer"+std::to_string(mode)+".yaml")).string());auto cmd=a.aim_legacy_reference({target},core::TimePoint{},23,false);selected[mode]=a.debug_aim_point.xyza[3];printf("LEGACY: high_delay=%g snapshot=%d true_w=%g command=%d selected_yaw=%g\n",mode?0.0:0.2,(int)target.kinematic_snapshot().estimate.has_value(),target.ekf_x()[7],cmd.control,selected[mode]);}
   check(std::abs(tools::limit_rad(selected[0]-selected[1]))>1e-3,"real legacy Target at +8 rad/s must use configured high-speed delay");
 }
 {
   auto f=make_frame(1,1000);std::list<Armor> a{make_armor(11,corners)};auto ev=make_evidence(f.key,11,corners);
   auto outpost_geometry=geometry;outpost_geometry.catalog.definitions[0].armor_name="outpost";ev.detections[0].classes.class_id=19;ev.detections[0].classes.number_id=6;a.front().name=ArmorName::outpost;
   auto batch=observation::build_observation_batch(a,ev,f);auto poses=solver.solve_observations_checked(*batch.batch,outpost_geometry);
   auto selected=observation::select_initial_observation(*batch.batch,poses,make_association_config());auto resolved=observation::resolve_geometry(batch.batch->observations[0],ev.definition,outpost_geometry);
   core::FrameCommitContext tx;tx.key=f.key;tx.image_time=f.timing.image_time;tx.kind=core::CommitKind::initialization;tx.calibration_key=f.calibration_key;tx.geometry_catalog_revision=geometry.catalog.revision;
   auto rule=make_initialization_config().model_rules.front();rule.model.armor_name="outpost";rule.model.rules.kind=core::ModelKind::outpost;rule.model.geometry=outpost_geometry.catalog.definitions[0];
   auto init=observation::make_initial_estimate(*selected,resolved,rule,f,tx,1);init.candidate->estimate.mean.values[7]=3;
   Target target;auto first=TargetTransactionProbe::initialize(target,*init.candidate);check(first.state_written,"convergence setup");
   for(int n=2;n<=13;++n){auto p=*target.kinematic_snapshot().estimate;auto plate=core::enumerate_model_armors(p)[0];Eigen::Vector3d xyz(plate.center_world_m.data());auto ypd=tools::xyz2ypd(xyz);observation::AcceptedObservationBatch ab;ab.key={1,(std::uint64_t)n};ab.image_time=f.timing.image_time;ab.prior_state_time=f.timing.image_time;ab.target_generation=p.target_generation;ab.geometry_catalog_revision=p.model.geometry_catalog_revision;observation::AcceptedMatch m;m.observation_id=n;m.model_index=0;m.pose.measurement={ypd[0],ypd[1],ypd[2],plate.yaw_rad};for(int i=0;i<4;++i)m.measurement_R[i][i]=.01;ab.matches.push_back(m);auto measure=tx;measure.key=ab.key;measure.expected=target.commit_cursor();measure.kind=core::CommitKind::measurement;auto r=TargetTransactionProbe::measure(target,measure,p,ab);check(r.state_written,"convergence measurement setup");}
   auto s=*target.kinematic_snapshot().estimate;auto future=f.timing.image_time+std::chrono::milliseconds(100);auto propagated=core::propagate_estimate(s,future);auto copy=target;copy.predict(future);
   printf("CONVERGENCE: snapshot_converged=%d core_w=%g target_predict_w=%g\n",s.model.rules.converged,propagated.estimate->mean.yaw_rate_rad_s(),copy.ekf_x()[7]);
   check(std::abs(propagated.estimate->mean.yaw_rate_rad_s()-copy.ekf_x()[7])<1e-12,"converged outpost snapshot and Target must use same propagation rules");
 }

 // Ambiguous IDs are isolated; unrelated observations remain available.
 {
   auto a=make_armor(11,corners), b=make_armor(22,corners);
   auto ev=make_evidence(frame.key,11,corners);
   auto conflicting=ev.detections.front();conflicting.classes.class_id=0;
   conflicting.geometry.corners[0].x+=100;
   ev.detections.push_back(conflicting);
   auto unique=make_evidence(frame.key,22,corners);ev.detections.push_back(unique.detections[0]);
   auto batch=observation::build_observation_batch({a,b},ev,frame);
   check(batch.batch && batch.batch->observations.size()==1 && batch.batch->observations[0].id==22,
     "conflicting class/corners quarantine ID11 while preserving unambiguous ID22");
   Tracker tracker(root+"/configs/standard3.yaml",solver);
   std::list<Armor> initial{a};auto initial_ev=make_evidence(frame.key,11,corners);
   auto first=tracker.track_frame(initial,frame,full_eligibility(),initial_ev,make_association_config(),geometry,make_initialization_config(),{},identity_transform(frame.key));
   auto next=make_frame(2,1016);auto ambiguous=make_evidence(next.key,11,corners);
   ambiguous.detections.push_back(conflicting);std::list<Armor> repeated{a};
   auto result=tracker.track_frame(repeated,next,full_eligibility(),ambiguous,make_association_config(),geometry,make_initialization_config(),{},identity_transform(next.key));
   check(first.commit.state_written && result.commit.kind==core::CommitKind::prediction_only && !result.found_this_frame &&
     result.estimate->last_accepted_observation_time==first.estimate->last_accepted_observation_time,
     "duplicate ID cannot authorize measurement consumption or observation renewal");
   check(std::any_of(result.rejected_observations.begin(),result.rejected_observations.end(),[](const auto&r){return r.observation_id==11 && r.reason==observation::Rejection::duplicate_id;}),
     "builder rejection is retained in real Tracker output");
   auto armor_batch=observation::build_observation_batch({a,a,b},unique,frame);
   check(armor_batch.batch && armor_batch.batch->observations.size()==1 && armor_batch.batch->observations[0].id==22,
     "duplicate final Armor IDs also cannot select a first candidate");
 }
 // All finite probabilities in (0,1) use a real df=4 quantile, not a small table.
 {
   auto cfg=*runtime::load_runtime_config(root+"/configs/predictive_roi.review.yaml");
   cfg.pipeline.association.max_reprojection_error_px=4;
   for(double probability:{.001,.1,.5,.9,.95,.975,.99,.999999}) {
     cfg.pipeline.association.nis_upper_probability=probability;
     check(runtime::validate_runtime_config(cfg,round_supported_backend()).empty(),"supported general probability passes startup");
     observation::Measurement4 r{};observation::MeasurementJacobian H{};core::StateCovariance P{};observation::Covariance4 R{};
     for(int i=0;i<4;++i)R[i][i]=1;
     auto stats=observation::evaluate_prior_innovation(r,H,P,R,cfg.pipeline.association);
     check(stats && stats->accepted && std::abs(1-std::exp(-stats->upper_threshold/2)*(1+stats->upper_threshold/2)-probability)<1e-10,
       "zero innovation is accepted and independent df4 CDF matches configured probability");
   }
   for(double probability : {-1., 0., 1., std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity()}) {
     cfg.pipeline.association.nis_upper_probability=probability;
     check(!runtime::validate_runtime_config(cfg,round_supported_backend()).empty(), "invalid probability is rejected at startup");
   }
   auto assoc=make_association_config();assoc.nis_upper_probability=.975;
   Tracker tracker(root+"/configs/standard3.yaml",solver);
   for(int n=1;n<=2;++n){auto f=make_frame(n,2000+n*16);std::list<Armor> a{make_armor(n,corners)};
     auto ev=make_evidence(f.key,n,corners);auto result=tracker.track_frame(a,f,full_eligibility(),ev,assoc,geometry,make_initialization_config(),{},identity_transform(f.key));
     check(result.found_this_frame && result.commit.state_written && result.commit.kind==(n==1?core::CommitKind::initialization:core::CommitKind::measurement),
       "probability .975 permits actual PnP initialization and the next real measurement");}
 }
 // Old Tracker produces a real motion state without corrected asset permission.
 {
   Tracker tracker(root+"/configs/standard3.yaml",solver);std::list<Target> targets;
   for(int n=0;n<10;++n){auto rotated=solver.reproject_armor(Eigen::Vector3d(6,0,0),kPi+.02*n,ArmorType::small,ArmorName::three);
     std::list<Armor>a{make_armor(n+1,rotated)};targets=tracker.track(a,frame.timing.image_time+std::chrono::milliseconds(n*16));}
   check(!targets.empty(),"original Tracker returns a target without corrected transactions");
   if(!targets.empty()){const auto & t=targets.front();auto motion=t.motion_state();
     check(motion && motion->yaw_rate_rad_s()==t.ekf_x()[7] && !t.kinematic_snapshot().estimate,
       "legacy Tracker motion remains readable without fabricating corrected snapshot eligibility");}
 }
 // G4 scheduler preserves global-search/observation clocks, G3 explicitly forbids localizer work.
 {
   roi::RoiConfig config;config.enabled=true;config.global_search_interval=core::Seconds{.2};config.recover_after_miss=core::Seconds{.05};
   roi::FrameFeedback fb;fb.key={1,1};fb.image_time=frame.timing.image_time;fb.inference_count=1;fb.localizer_inference_count=1;
   fb.executed_mode=roi::DetectionMode::periodic_full;fb.formal_commit_count=1;fb.found_this_frame=true;fb.last_accepted_observation_time=fb.image_time;
   auto forbidden=roi::update_scheduler({},fb,config,0);
   check(forbidden.reason==roi::Reason::unsupported_backend && !forbidden.state.last_processed,"G3 zero extra-network budget remains enforced");
   auto over_budget=fb;over_budget.localizer_inference_count=2;
   check(roi::update_scheduler({},over_budget,config,1).reason==roi::Reason::unsupported_backend,
     "G4 localizer cannot exceed its explicitly granted budget");
   auto update=roi::update_scheduler({},fb,config,1);
   check(update.reason==roi::Reason::none && update.state.last_global_search_time==fb.image_time &&
     update.state.last_accepted_observation_time==fb.image_time,"G4 updates both clocks after budgeted localizer inference");
   roi::SnapshotResult snapshot;snapshot.estimate.emplace();snapshot.reason=core::EstimateFailure::none;
   roi::RoiBoundsResult bounds;bounds.reason=roi::Reason::none;bounds.crop=core::CropRect{0,0,640,640};
   auto later=make_frame(2,1201);
   auto plan=roi::choose_detection_plan(core::ExecutionProfile::corrected_baseline,later,full_eligibility(),snapshot,bounds,update.state,config);
   check(plan.mode==roi::DetectionMode::periodic_full,"G4 periodic full search still fires after localizer frame");
   fb.key.frame_id=2;fb.image_time=frame.timing.image_time+std::chrono::milliseconds(16);fb.executed_mode=roi::DetectionMode::predicted_roi;
   fb.formal_commit_count=0;fb.found_this_frame=false;fb.last_accepted_observation_time.reset();
   auto miss=roi::update_scheduler(update.state,fb,config,1);
   check(miss.reason==roi::Reason::none && miss.state.last_processed->frame_id==2 &&
     miss.state.last_accepted_observation_time==frame.timing.image_time,"G4 miss advances frame but never renews observation time");
   later=make_frame(3,1060);plan=roi::choose_detection_plan(core::ExecutionProfile::corrected_baseline,later,full_eligibility(),snapshot,bounds,miss.state,config);
   check(plan.mode==roi::DetectionMode::full_search && plan.reason==roi::Reason::sustained_miss,"G4 misses still trigger full-search recovery");
 }

 // Compare the same formal outpost state before/after convergence for both signs.
 for (double sign : {-1., 1.}) {
   Tracker seed(root+"/configs/standard3.yaml",solver);
   std::list<Armor> armor{make_armor(1,corners)};auto evidence=make_evidence(frame.key,1,corners);
   auto initialized=seed.track_frame(armor,frame,full_eligibility(),evidence,make_association_config(),geometry,make_initialization_config(),{},identity_transform(frame.key));
   observation::InitializationCandidate candidate;
   candidate.estimate=*initialized.estimate;
   candidate.estimate.model.rules.kind=core::ModelKind::outpost;
   candidate.estimate.model.armor_name="outpost";
   candidate.estimate.model.geometry.armor_name="outpost";
   candidate.estimate.mean.values[7]=sign*3;
   candidate.transaction.key=frame.key;candidate.transaction.image_time=frame.timing.image_time;
   candidate.transaction.kind=core::CommitKind::initialization;candidate.transaction.calibration_key=frame.calibration_key;
   candidate.transaction.geometry_catalog_revision=geometry.catalog.revision;
   candidate.consumed_observation_ids={1};
   Target target;check(TargetTransactionProbe::initialize(target,candidate).state_written,"signed outpost fixture formally initializes");
   for(int n=1;n<=13;++n){
     if(n>1){auto p=*target.kinematic_snapshot().estimate;auto plate=core::enumerate_model_armors(p)[0];
       Eigen::Vector3d xyz(plate.center_world_m.data());auto ypd=tools::xyz2ypd(xyz);
       observation::AcceptedObservationBatch batch;batch.key={1,static_cast<std::uint64_t>(n)};
       batch.image_time=frame.timing.image_time;batch.prior_state_time=p.state_time;
       batch.target_generation=p.target_generation;batch.geometry_catalog_revision=p.model.geometry_catalog_revision;
       observation::AcceptedMatch match;match.observation_id=n;match.model_index=0;
       match.pose.measurement={ypd[0],ypd[1],ypd[2],plate.yaw_rad};for(int j=0;j<4;++j)match.measurement_R[j][j]=.01;
       batch.matches.push_back(match);auto tx=candidate.transaction;tx.key=batch.key;tx.expected=target.commit_cursor();tx.kind=core::CommitKind::measurement;
       check(TargetTransactionProbe::measure(target,tx,p,batch).state_written,"signed outpost real measurement commits");
     }
     const auto before=*target.kinematic_snapshot().estimate;
     check(before.model.rules.converged==(n-1>10),"convergence changes only after the established measurement count");
     auto query=make_frame(100+n,1100);auto context=geometry;context.catalog.definitions[0]=before.model.geometry;
     roi::RoiConfig rc;rc.enabled=true;
     auto roi_prediction=roi::predict_to_frame(before,query,full_eligibility(),context,rc);
     auto direct=core::propagate_estimate(before,query.timing.image_time);auto copy=target;copy.predict(query.timing.image_time);
     bool same=roi_prediction.estimate.has_value() && direct.estimate.has_value();
     if(same)for(int i=0;i<11;++i){same=same && std::abs(direct.estimate->mean.values[i]-copy.ekf_x()[i])<1e-12;
       for(int j=0;j<11;++j)same=same && std::abs(direct.estimate->covariance[i][j]-copy.ekf().P(i,j))<1e-10;}
     check(same && roi_prediction.estimate->mean.values==direct.estimate->mean.values,
       "core, ROI and control Target copy agree before/after convergence and for both yaw-rate signs");
     const auto after=*target.kinematic_snapshot().estimate;
     check(after.mean.values==before.mean.values && after.covariance==before.covariance &&
       after.state_revision==before.state_revision && after.model.rules.converged==before.model.rules.converged,
       "snapshot and ROI queries leave the formal state and convergence metadata unchanged");
   }
 }
 std::filesystem::remove_all(scratch);
 printf("round3 %d checks %d failures\n",g_checks,g_failures);return g_failures?1:0;
}
