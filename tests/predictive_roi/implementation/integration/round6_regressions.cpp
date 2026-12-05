#define main fixture_main
#include "tests/predictive_roi/implementation/m05/m05_track_frame_transaction.cpp"
#undef main
#include "tasks/auto_aim/core/time_alignment.hpp"
#include "tasks/auto_aim/observation/quality.hpp"
#include "tasks/auto_aim/runtime/frame_processor.hpp"
#include "io/pose_history.hpp"
#include <yaml-cpp/yaml.h>
using namespace auto_aim;
namespace auto_aim {
struct TrackerSnapshotProbe { static Target & target(Tracker & tracker) { return tracker.target_; } };
struct TargetTransactionProbe {
  static void dirty_history(Target & target) {
    target.is_converged_=true; target.update_count_=30; target.switch_count_=9;
    target.is_switch_=true; target.jumped=true; target.last_id=2;
  }
  static bool clean_history(const Target & target) {
    return !target.is_converged_ && target.update_count_==0 && target.switch_count_==0 &&
      !target.is_switch_ && !target.jumped && target.last_id==0;
  }
};
}

int main() {
 const std::string root=M05_REPOSITORY_ROOT;
 Solver solver(root+"/configs/standard3.yaml");
 auto geometry=make_context();
 auto corners=solver.reproject_armor(Eigen::Vector3d(6,0,0),kPi,ArmorType::small,ArmorName::three);
 {
   core::StateVector x{};x[8]=.3;
   core::StateCovariance p{};for(int i=0;i<11;++i)p[i][i]=.1;
   core::ModelRules r;r.kind=core::ModelKind::outpost;r.converged=true;
   for(double speed:{8.0,-8.0}) {
     x[7]=speed;
     auto result=core::propagate_raw(x,p,.1,r);
     double expected=std::copysign(2.51,speed)*.1;
     std::printf("OUTPOST speed=%g yaw=%g expected=%g final_w=%g\n",speed,result.mean[6],expected,result.mean[7]);
     check(std::abs(result.mean[7]-std::copysign(2.51,speed))<1e-12,"outpost final rate independently equals signed 2.51");
     check(x[7]==speed && x[6]==0,"outpost propagation leaves input state untouched");
     check(std::abs(result.mean[6]-expected)<1e-10,"converged outpost clamp must occur before F*x, as upstream Target::predict does");
   }
 }
 {
   auto g=geometry;auto four=g.catalog.definitions[0];four.definition_key="synthetic_four";four.armor_name="four";g.catalog.definitions.push_back(four);
   auto init=make_initialization_config();auto rule=init.model_rules[0];rule.model.geometry=four;rule.model.armor_name="four";init.model_rules.push_back(rule);
   Tracker tracker(root+"/configs/standard3.yaml",solver);
   auto f=make_frame(1,1000);std::list<Armor>a{make_armor(1,corners)};auto ev=make_evidence(f.key,1,corners);
   auto first=tracker.track_frame(a,f,full_eligibility(),ev,make_association_config(),g,init,{},identity_transform(f.key));
   check(first.commit.state_written && first.found_this_frame,"lost recovery fixture initializes");
   f=make_frame(2,1016);a.clear();ev.key=f.key;ev.detections.clear();
   auto missed=tracker.track_frame(a,f,full_eligibility(),ev,make_association_config(),g,init,{},identity_transform(f.key));
   check(tracker.state()=="lost","detecting miss makes real tracker lost");
   f=make_frame(3,1032);
   auto four_corners=solver.reproject_armor(Eigen::Vector3d(6,1,0),kPi,ArmorType::small,ArmorName::four);
   a={make_armor(3,four_corners)};a.front().name=ArmorName::four;a.front().class_id=13;
   ev=make_evidence(f.key,3,four_corners);ev.detections[0].classes.class_id=13;ev.detections[0].classes.number_id=4;
   Tracker fresh(root+"/configs/standard3.yaml",solver);auto fresh_armors=a;
   auto positive=fresh.track_frame(fresh_armors,f,full_eligibility(),ev,make_association_config(),g,init,{},identity_transform(f.key));
   check(positive.found_this_frame && positive.estimate && positive.estimate->model.armor_name=="four","identical new-target detection and model are initializable in a fresh tracker");
   auto found=tracker.track_frame(a,f,full_eligibility(),ev,make_association_config(),g,init,{},identity_transform(f.key));
   std::printf("LOST_RECOVERY state=%s commit=%d found=%d estimate=%s generation=%llu\n",tracker.state().c_str(),int(found.commit.kind),found.found_this_frame,found.estimate?found.estimate->model.armor_name.c_str():"none",found.commit.resulting_cursor.target_generation);
   check(found.found_this_frame && found.estimate && found.estimate->model.armor_name=="four","lost tracker must release old model and initialize a legal newly seen target");
   check(found.commit.kind==core::CommitKind::initialization &&
     found.commit.resulting_cursor.target_generation==first.commit.resulting_cursor.target_generation+1 &&
     found.commit.resulting_cursor.state_revision==missed.commit.resulting_cursor.state_revision+1 &&
     found.formal_prediction_count==0,"detecting-loss reacquisition uses exactly one initialization in a new generation");
   auto repeat=tracker.track_frame(a,f,full_eligibility(),ev,make_association_config(),g,init,{},identity_transform(f.key));
   check(!repeat.commit.state_written,"reacquisition frame cannot commit twice");

   // Reach tracking and exhaust temp_lost through actual frames/state machine.
   Tracker tracked(root+"/configs/standard3.yaml",solver);
   auto step=[&](int n,bool present,bool use_four=false) {
     auto frame=make_frame(n,1000+(n-1)*16);
     auto points=use_four?four_corners:corners;
     auto evidence=make_evidence(frame.key,n,points);
     std::list<Armor> armors;
     if(present) {
       armors={make_armor(n,points)};
       if(use_four) { armors.front().name=ArmorName::four;armors.front().class_id=13;
         evidence.detections[0].classes.class_id=13;evidence.detections[0].classes.number_id=4; }
     } else evidence.detections.clear();
     return tracked.track_frame(armors,frame,full_eligibility(),evidence,make_association_config(),g,init,{},identity_transform(frame.key));
   };
   for(int n=1;n<=5;++n) check(step(n,true).found_this_frame,"tracking fixture has real accepted measurements");
   check(tracked.state()=="tracking","real observations establish tracking");
   auto before=step(6,false);
   check(tracked.state()=="temp_lost","tracking miss enters temp_lost");
   for(int n=7;n<=21;++n) before=step(n,false);
   check(tracked.state()=="lost","temp_lost budget really exhausts before old observation age");
   TargetTransactionProbe::dirty_history(TrackerSnapshotProbe::target(tracked));
   auto recovered=step(22,true,true);
   check(recovered.found_this_frame && recovered.estimate && recovered.estimate->model.armor_name=="four",
     "exhausted temp_lost reacquires a different legal target immediately");
   check(recovered.commit.resulting_cursor.state_revision==before.commit.resulting_cursor.state_revision+1 &&
     recovered.commit.resulting_cursor.target_generation==before.commit.resulting_cursor.target_generation+1 &&
     recovered.commit.kind==core::CommitKind::initialization,"temp_lost recovery performs one new-generation transaction");
   check(TargetTransactionProbe::clean_history(TrackerSnapshotProbe::target(tracked)) &&
     recovered.estimate && !recovered.estimate->model.rules.converged,"new generation clears convergence and armor switching metadata");
 }
 {
   observation::NoiseCalibrationAsset asset;asset.calibration_key="synthetic_noise";asset.independent_dataset_key="independent_synthetic";
   asset.definition=geometry.catalog.definitions[0].compatible_observation;asset.network_size={640,640};asset.independently_validated=true;
   observation::NoiseModelPayload p;p.model_key="synthetic_noise_model";p.evidence_key="independent_synthetic";p.model_form="gaussian_measurement_covariance";
   p.model_version="1";p.applicability="standard3/synthetic@640";p.measurement_order="yaw,pitch,distance,armor_yaw";p.covariance_frame="measurement_ypda";p.units="rad,m";
   for(int i=0;i<4;++i)p.measurement_covariance[i][i]=.001;
   asset.payload=p;observation::NoiseConfig noise;noise.calibrated_noise_enabled=true;noise.assets={asset};
   check(observation::validate_noise_assets(noise).empty(),"complete bound numerical noise asset validates");
   Tracker tracker(root+"/configs/standard3.yaml",solver);
   auto f=make_frame(1,1000);std::list<Armor>a{make_armor(1,corners)};auto ev=make_evidence(f.key,1,corners);
   auto first=tracker.track_frame(a,f,full_eligibility(),ev,make_association_config(),geometry,make_initialization_config(),noise,identity_transform(f.key));
   check(first.commit.state_written,"noise fixture initializes");
   f=make_frame(2,1016);a={make_armor(2,corners)};ev=make_evidence(f.key,2,corners);
   auto second=tracker.track_frame(a,f,full_eligibility(),ev,make_association_config(),geometry,make_initialization_config(),noise,identity_transform(f.key));
   auto batch=*observation::build_observation_batch(a,ev,f).batch;auto poses=solver.solve_observations_checked(batch,geometry);
   check(!poses.hypotheses.empty() && !second.quality_records.empty(),"calibrated production fixture produces real poses and bound quality");
   auto manually_bound=poses.hypotheses.front();manually_bound.noise_calibration_key=asset.calibration_key;
   auto direct=observation::choose_measurement_noise(manually_bound,second.quality_records.front(),noise);
   check(direct.used_calibration,"same numerical asset and quality succeed only when test manually injects the missing pose calibration binding");
   std::printf("CALIBRATED_PRODUCTION decisions=%zu used=%d reason=%s\n",second.noise_decisions.size(),!second.noise_decisions.empty()&&second.noise_decisions[0].used_calibration,second.noise_decisions.empty()?"none":second.noise_decisions[0].fallback_reason.c_str());
   check(!second.noise_decisions.empty() && second.noise_decisions[0].used_calibration,"real checked PnP and Tracker must be able to select a complete matching calibrated noise asset");
   auto pair=[&](const observation::NoiseConfig & config, std::optional<double> probability=std::nullopt) {
     Tracker real(root+"/configs/standard3.yaml",solver);
     auto frame=make_frame(1,1000);auto evidence=make_evidence(frame.key,1,corners);
     std::list<Armor> armors{make_armor(1,corners)};
     auto initialized=real.track_frame(armors,frame,full_eligibility(),evidence,make_association_config(),geometry,make_initialization_config(),config,identity_transform(frame.key));
     check(initialized.found_this_frame,"real noise comparison initializes");
     auto moved=solver.reproject_armor(Eigen::Vector3d(6,.03,0),kPi,ArmorType::small,ArmorName::three);
     frame=make_frame(2,1016);evidence=make_evidence(frame.key,2,moved);armors={make_armor(2,moved)};
     auto association=make_association_config();
     if(probability) association.nis_upper_probability=*probability;
     return real.track_frame(armors,frame,full_eligibility(),evidence,association,geometry,make_initialization_config(),config,identity_transform(frame.key));
   };
   const auto loaded=runtime::load_runtime_config(root+"/tests/predictive_roi/implementation/integration/round6_noise.yaml");
   check(observation::validate_noise_assets(loaded->pipeline.noise).empty() &&
     loaded->pipeline.noise.assets[0].payload &&
     loaded->pipeline.noise.assets[0].payload->measurement_covariance==p.measurement_covariance,
     "runtime YAML preserves complete numerical noise payload and binding");
   auto calibrated=pair(loaded->pipeline.noise), legacy=pair({});
   check(calibrated.found_this_frame&&legacy.found_this_frame&&calibrated.estimate&&legacy.estimate,
     "actual Solver/Tracker produce both noise posteriors");
   if(!calibrated.noise_decisions.empty()&&!legacy.noise_decisions.empty()&&calibrated.estimate&&legacy.estimate) {
     const auto & decision=calibrated.noise_decisions[0];
     check(decision.used_calibration && decision.calibration_key==asset.calibration_key &&
       decision.measurement_R==p.measurement_covariance,"selected asset identity and exact numeric R reach the real gate");
     roi::DebugRecord record;record.noise_decisions=calibrated.noise_decisions;
     const auto persisted=YAML::Load(roi::serialize_record(record))["noise_decisions"][0];
     check(persisted["used_calibration"].as<bool>() && persisted["calibration_key"].as<std::string>()==asset.calibration_key &&
       persisted["measurement_R"][0][0].as<double>()==.001,"runtime log persists actual selected noise asset and covariance");

     check(calibrated.prior_innovations[0].nis!=legacy.prior_innovations[0].nis,
       "calibrated R changes actual prior innovation statistic");
     check(calibrated.estimate->covariance!=legacy.estimate->covariance &&
       calibrated.estimate->mean.values!=legacy.estimate->mean.values,"calibrated R affects real posterior mean and covariance");
     // Independent chi-square(4) CDF places one common gate between the two
     // real NIS values: only the configured noise changes the outcome.
     const double threshold=(calibrated.prior_innovations[0].nis+legacy.prior_innovations[0].nis)/2;
     const double probability=1-std::exp(-threshold/2)*(1+threshold/2);
     check(probability>0&&probability<1,"independent CDF produces a valid shared gate probability");
     auto gated_calibrated=pair(loaded->pipeline.noise,probability), gated_legacy=pair({},probability);
     check(!gated_calibrated.found_this_frame && gated_legacy.found_this_frame &&
       gated_calibrated.commit.kind==core::CommitKind::prediction_only && gated_legacy.commit.kind==core::CommitKind::measurement,
       "same real PnP and gate policy change acceptance solely through calibrated R");
     check(gated_calibrated.commit.consumed_observation_ids.empty() && gated_calibrated.estimate &&
       gated_calibrated.estimate->last_accepted_observation_time==make_frame(1,1000).timing.image_time,
       "noise-gated rejection does not consume or renew the real observation");

   }
   for(int mismatch=0;mismatch<4;++mismatch) {
     auto wrong=noise;
     if(mismatch==0) wrong.assets[0].definition.weights_key="other_weights";
     if(mismatch==1) wrong.assets[0].definition.keypoint_definition_key="other_points";
     if(mismatch==2) wrong.assets[0].network_size={320,320};
     if(mismatch==3) {auto duplicate=asset;duplicate.calibration_key="ambiguous_other";wrong.assets.push_back(duplicate);}
     auto result=pair(wrong);
     check(result.found_this_frame&&!result.noise_decisions.empty()&&!result.noise_decisions[0].used_calibration,
       "real production rejects mismatched or ambiguous noise assets");
     if(result.estimate&&legacy.estimate) check(result.estimate->covariance==legacy.estimate->covariance,
       "rejected noise asset keeps original posterior R");
   }
   auto many=noise;auto unrelated=asset;unrelated.calibration_key="unrelated";unrelated.definition.weights_key="other_weights";
   many.assets.insert(many.assets.begin(),unrelated);
   auto selected=pair(many);
   check(!selected.noise_decisions.empty()&&selected.noise_decisions[0].used_calibration&&
     selected.noise_decisions[0].calibration_key==asset.calibration_key,"selection chooses matching asset rather than first configured asset");

 }
 {
   core::TimingCalibration cal;
   auto f=make_frame(1,1000);f.timing=core::make_frame_timing(f.timing.image_time,f.timing.image_time,core::TimestampMeaning::host_sdk_return,cal);
   auto query=*core::make_imu_query(f.timing,cal,core::TimePolicy::bounded_receive_time_compatibility);
   io::ImuAlignment alignment;alignment.q=Eigen::Quaterniond::Identity();alignment.bracketed=true;alignment.requested_time=query.imu_host_query_time;
   alignment.host_receive_before=query.imu_host_query_time-std::chrono::milliseconds(1);alignment.host_receive_after=query.imu_host_query_time+std::chrono::milliseconds(1);
   f.pose=core::make_aligned_pose(&alignment,query,cal);
   core::FramePolicy policy;policy.observation_time_policy=core::TimePolicy::bounded_receive_time_compatibility;policy.crop_time_policy=core::TimePolicy::bounded_receive_time_compatibility;
   policy.max_pose_age=core::Seconds{.02};policy.max_processing_age=core::Seconds{.03};policy.max_alignment_error=core::Seconds{.003};
   auto e=core::evaluate_frame(f,{},policy,f.timing.image_time);
   std::printf("UNBOUNDED_COMPATIBILITY quality=%d bound=%d update=%d crop=%d\n",int(f.pose.quality),int(f.pose.time_error_bound.has_value()),e.allow_state_update,e.allow_predictive_crop);
   check(!e.allow_state_update,"bounded compatibility cannot grant a measurement update with completely unknown timing and no bound");
   check(e.allow_detection&&!e.allow_predictive_crop,"unbounded compatibility retains full image detection only");
   Tracker denied(root+"/configs/standard3.yaml",solver);
   std::list<Armor> armors{make_armor(1,corners)};auto evidence=make_evidence(f.key,1,corners);
   auto refused=denied.track_frame(armors,f,e,evidence,make_association_config(),geometry,make_initialization_config(),{},identity_transform(f.key));
   check(!refused.commit.state_written&&!refused.found_this_frame&&refused.commit.consumed_observation_ids.empty(),
     "unbounded timing cannot initialize or consume observation through real Tracker");
   Tracker active(root+"/configs/standard3.yaml",solver);
   auto initial_frame=make_frame(1,984);auto initial_evidence=make_evidence(initial_frame.key,1,corners);
   std::list<Armor> initial_armors{make_armor(1,corners)};
   auto initialized=active.track_frame(initial_armors,initial_frame,full_eligibility(),initial_evidence,make_association_config(),geometry,make_initialization_config(),{},identity_transform(initial_frame.key));
   f.key.frame_id=2;evidence=make_evidence(f.key,2,corners);armors={make_armor(2,corners)};
   auto blocked=active.track_frame(armors,f,e,evidence,make_association_config(),geometry,make_initialization_config(),{},identity_transform(f.key));
   auto unchanged=TrackerSnapshotProbe::target(active).kinematic_snapshot();
   check(initialized.found_this_frame&&!blocked.commit.state_written&&!blocked.found_this_frame&&unchanged.estimate&&
     unchanged.estimate->last_accepted_observation_time==initial_frame.timing.image_time&&
     TrackerSnapshotProbe::target(active).commit_cursor().state_revision==initialized.commit.resulting_cursor.state_revision,
     "unbounded compatibility cannot enter EKF or renew a real target's observation time/revision");
   // Real timing factories can also produce bounded (non-verified) evidence.
   cal.camera_receive_minus_exposure=core::Seconds{.002};cal.imu_receive_minus_sample=core::Seconds{.001};
   cal.image_time_error_bound=core::Seconds{.0005};cal.imu_time_error_bound=core::Seconds{.0005};
   f.timing=core::make_frame_timing(f.timing.image_time,f.timing.image_time,core::TimestampMeaning::host_sdk_return,cal);
   query=*core::make_imu_query(f.timing,cal,core::TimePolicy::bounded_receive_time_compatibility);
   alignment.requested_time=query.imu_host_query_time;alignment.host_receive_before=query.imu_host_query_time-std::chrono::milliseconds(1);
   alignment.host_receive_after=query.imu_host_query_time+std::chrono::milliseconds(1);
   f.pose=core::make_aligned_pose(&alignment,query,cal);
   e=core::evaluate_frame(f,{},policy,f.timing.image_time);
   check(f.pose.quality==core::PoseQuality::bounded&&e.allow_state_update&&e.allow_predictive_crop,
     "real bounded factory chain with finite explicit errors permits compatibility");

 }
 {
   core::StateVector x{}; x[8]=.3;
   core::StateCovariance p{};for(int i=0;i<11;++i)p[i][i]=.1;
   core::ModelRules r;r.kind=core::ModelKind::outpost;
   for(bool converged:{false,true}) for(double speed:{-8.,-1.,1.,8.}) {
     x[7]=speed;r.converged=converged;
     auto result=core::propagate_raw(x,p,.1,r);
     double expected=converged&&std::abs(speed)>2?std::copysign(2.51,speed):speed;
     check(std::abs(result.mean[6]-.1*expected)<1e-12 && std::abs(result.mean[7]-expected)<1e-12,
       "independent yaw/rate values cover convergence and positive/negative speeds");
   }
 }
 {
   auto f=make_frame(1,1000);f.pose.image_reference_time=f.timing.image_time;
   f.pose.quality=core::PoseQuality::bounded;f.pose.time_error_bound=core::Seconds{.001};
   core::FramePolicy policy;policy.observation_time_policy=core::TimePolicy::bounded_receive_time_compatibility;
   policy.crop_time_policy=policy.observation_time_policy;policy.max_alignment_error=core::Seconds{.003};
   auto permits=[&](){return core::evaluate_frame(f,{},policy,f.timing.image_time);};
   check(permits().allow_state_update && permits().allow_predictive_crop,"explicit bounded evidence within tolerance permits compatible update/crop");
   for(double bound:{-.001,.004,std::numeric_limits<double>::infinity(),std::numeric_limits<double>::quiet_NaN()}) {
     f.pose.time_error_bound=core::Seconds{bound};auto e=permits();
     check(e.allow_detection&&!e.allow_state_update&&!e.allow_predictive_crop,"invalid/excessive bounded evidence permits detection only");
   }
   f.pose.time_error_bound=core::Seconds{.001};policy.max_alignment_error.reset();
   check(!permits().allow_state_update,"compatibility requires a declared tolerance");
   policy.max_alignment_error=core::Seconds{.003};f.pose.time_error_bound.reset();
   check(permits().allow_detection&&!permits().allow_state_update,"bounded label without actual error bound cannot update");
 }
 std::printf("round6: %d checks %d failures\n",g_checks,g_failures);
 return g_failures?1:0;
}
