// Permanent adversarial acceptance derived from the independent Dec 04 review.
// Tensor and PnP fixtures below are explicitly synthetic. All algorithms are production implementations.
#define main original_m05_test_main
#include "tests/predictive_roi/implementation/m05/m05_track_frame_transaction.cpp"
#undef main
#include "tasks/auto_aim/yolo.hpp"
#include "tasks/auto_aim/aimer.hpp"
#include "tasks/auto_aim/shooter.hpp"
#include "tasks/auto_aim/runtime/control.hpp"
#include "tasks/auto_aim/roi/debug.hpp"
#include "tasks/auto_aim/core/time_alignment.hpp"
#include "tasks/omniperception/decider.hpp"
#include <filesystem>
#include <fstream>
#include <yaml-cpp/yaml.h>
#include <unistd.h>
#include "io/frame_delivery.hpp"
#include "tasks/auto_aim/evaluation/replay.hpp"
#include "tasks/auto_aim/runtime/frame_processor.hpp"

namespace auto_aim {
struct TargetTransactionProbe {
  static core::CommitReceipt initialize(Target &target,const observation::InitializationCandidate &c) {return target.commit_initial_estimate(c);}
  static core::CommitReceipt measure(Target &target,const core::FrameCommitContext &c,const core::EstimateSnapshot &p,const observation::AcceptedObservationBatch &a) {return target.commit_associated_frame(c,p,a);}
};
}

std::string cpu_config(const std::string &root)
{
  auto yaml = YAML::LoadFile(root+"/configs/standard3.yaml");
  yaml["device"] = "CPU";
  yaml["yolov5_model_path"] = root + "/assets/yolov5.xml";
  yaml["use_traditional"] = false;
  yaml["classify_model"] = root + "/assets/tiny_resnet.onnx";
  const auto path = root+"/build/dec04-formal-"+std::to_string(getpid())+".yaml";
  std::ofstream out(path); out << yaml;
  return path;
}

cv::Mat v5_output(int rows, float logit = 10)
{
  cv::Mat output=cv::Mat::zeros(rows,22,CV_32F);
  const float values[]{300,300,300,320,340,320,340,300};
  for (int r=0;r<rows;++r) {
    for(int i=0;i<8;++i) output.at<float>(r,i)=values[i];
    output.at<float>(r,8)=logit;
    output.at<float>(r,10)=10;
    output.at<float>(r,16)=10;
  }
  return output;
}

int main(int argc, char **argv)
{
  using namespace auto_aim;
  const std::string probe = argc > 1 ? argv[1] : "";
  const std::string root = M05_REPOSITORY_ROOT;
  if (probe == "capture_adapter") {
    io::CaptureDelivery delivery;
    delivery.enable();
    cv::Mat image(2,2,CV_8UC3,cv::Scalar::all(0));
    for (int i=1;i<=3;++i) { image.setTo(cv::Scalar::all(i)); delivery.publish(image,core::TimePoint{std::chrono::milliseconds(i)}); }
    image.setTo(cv::Scalar::all(99));
    const auto captured=delivery.take_until(core::Clock::now());
    check(captured && captured->key.frame_id==3 && captured->original_image->at<cv::Vec3b>(0,0)[0]==3,
      "real driver adapter delivers latest owned frame 3 after publications 1/2/3");
    const auto epoch=captured->key.stream_epoch;
    delivery.begin_stream();delivery.publish(image,core::Clock::now());
    check(delivery.take_until(core::Clock::now())->key.stream_epoch!=epoch,"driver reconnect changes epoch at producer");
    check(!delivery.take_until(core::Clock::now()+std::chrono::milliseconds(1)),"driver adapter waiting is bounded");
  } else if (probe == "nonempty_commit") {
    const auto path=cpu_config(root);
    YOLO detector(path); Solver solver(root+"/configs/standard3.yaml"); Tracker tracker(path,solver);
    omniperception::Decider decider(root+"/configs/sentry.yaml");
    for(int id=1;id<=2;++id) {
      auto frame=make_frame(id,1000+id*16);
      const auto points=solver.reproject_armor(Eigen::Vector3d(6,0,0),kPi,ArmorType::small,ArmorName::three);
      auto tensor=v5_output(2); // two real-layout synthetic anchors of the same plate
      for(int r=0;r<2;++r) { tensor.at<float>(r,9)=10; tensor.at<float>(r,10)=0; } // sentry enemy is blue
      const int order[]{0,3,2,1};
      for(int row=0;row<2;++row) for(int j=0;j<4;++j) {
        tensor.at<float>(row,j*2)=points[order[j]].x*(640.f/1440);
        tensor.at<float>(row,j*2+1)=points[order[j]].y*(480.f/1080);
      }
      auto decoded=roi::decode_yolov5_output(tensor,frame.key);
      decoded.definition=make_context().catalog.definitions[0].compatible_observation;
      auto transform=identity_transform(frame.key);
      transform.original_size={1440,1080};transform.crop={0,0,1440,1080};
      transform.network_size={640,640};transform.resized_size={640,480};
      transform.scale_x=640.0/1440;transform.scale_y=480.0/1080;transform.pad_right=0;transform.pad_bottom=160;
      cv::Mat image(1080,1440,CV_8UC3,cv::Scalar::all(0));
      auto detections=detector.finish_decoded_frame(decoded,transform,image,observation::CornerRefinementPolicy::detector_only);
      check(detections.armors.size()==1,"nonempty decoder uses configured confidence, NMS and backend business filter");
      decider.armor_filter(detections.armors);decider.set_priority(detections.armors);
      const auto result=tracker.track_frame(detections.armors,frame,full_eligibility(),*detections.evidence,
        make_association_config(),make_context(),make_initialization_config(),{},transform);
      check(result.commit.state_written && result.commit.consumed_observation_ids.size()==1,
        "real-layout decode, restore, business filter, checked PnP and Tracker formally commit");
      check(result.commit.kind==(id==1?core::CommitKind::initialization:core::CommitKind::measurement),
        "first decoded image initializes and second decoded image updates");
      if(result.targets) check(decider.get_target_info(detections.armors,*result.targets)[2]==1,
        "only committed checked PnP data is marked valid for publication");
    }
  } else if (probe == "replay_runtime") {
    const auto dir=std::filesystem::path(root)/"build"/("replay-formal-"+std::to_string(getpid()));
    std::filesystem::create_directories(dir);
    auto config=YAML::LoadFile(cpu_config(root));
    const auto sentry=YAML::LoadFile(root+"/configs/sentry.yaml");
    for(const auto & node:sentry) if(!config[node.first.as<std::string>()].IsDefined()) config[node.first.as<std::string>()]=YAML::Clone(node.second);
    const auto review=YAML::LoadFile(root+"/configs/predictive_roi.review.yaml");
    for(const auto & node:review) config[node.first.as<std::string>()]=YAML::Clone(node.second);
    config["association"]["max_reprojection_error_px"]=12;
    config["time_calibration"]["camera_receive_minus_exposure_ms"]=0;
    config["time_calibration"]["imu_receive_minus_sample_ms"]=0;
    config["time_calibration"]["image_time_error_bound_ms"]=1;
    config["time_calibration"]["imu_time_error_bound_ms"]=1;
    config["time_calibration"]["evidence_key"]="explicit_synthetic_fixture";
    {std::ofstream f(dir/"config.yaml");f<<config;}
    cv::imwrite((dir/"frame.png").string(),cv::Mat(1080,1440,CV_8UC3,cv::Scalar::all(0)));
    YAML::Node manifest;manifest["domain"]="synthetic";manifest["config_path"]="config.yaml";
    for(int i:{1,2,2,3,4,5}) {
      YAML::Node frame;frame["frame_id"]=i;frame["stream_epoch"]=1;frame["image"]="frame.png";
      frame["sdk_return_ns"]=1000000000LL+i*16000000LL;frame["calibration_key"]="standard3";
      for(double q:{1.,0.,0.,0.}) frame["q_wxyz"].push_back(q);
      if(i==4) frame["sdk_return_ns"]=1000000000LL; // out of order, including U
      if(i==5) frame["q_wxyz"][0]=0.; // zero quaternion cannot become verified
      manifest["frames"].push_back(frame);
    }
    {std::ofstream f(dir/"manifest.yaml");f<<manifest;}
    evaluation::ReplayRunner runner;
    evaluation::ExperimentSpec spec;spec.recording_manifest=(dir/"manifest.yaml").string();
    spec.domain=evaluation::ValidationDomain::synthetic;spec.calibration_key="standard3";
    for(auto path:{evaluation::ExperimentPath::upstream,evaluation::ExperimentPath::corrected_full,
                   evaluation::ExperimentPath::corrected_roi,evaluation::ExperimentPath::corrected_full}) {
      spec.path=path;const auto report=runner.run(spec);
      check(report.frames==6 && report.rejected_frames==3 && report.misses==3,
        "U/C/R replay rejects duplicate, negative dt and bad quaternion, with independent repeated runs");
      check(report.evidence_key.find("executed:synthetic")==0 && !report.labeled_recall && !report.end_to_end_p95_ms,
        "synthetic replay reports execution without inventing accuracy or hardware metrics");
    }
    std::filesystem::remove_all(dir);
  } else if (probe == "runtime_logging") {
    const auto path=cpu_config(root);
    YOLO detector(path);Solver solver(path);Tracker tracker(path,solver);
    Aimer aimer(path);Shooter shooter(path);omniperception::Decider decider(root+"/configs/sentry.yaml");
    runtime::FrameProcessor processor(detector,tracker,solver,decider,aimer,shooter);
    auto config=std::make_shared<runtime::RuntimeConfig>();
    config->pipeline.profile=core::ExecutionProfile::corrected_baseline;
    config->pipeline.revision="explicit_synthetic_logging";
    config->pipeline.geometry=make_context();config->pipeline.association=make_association_config();
    config->initialization=make_initialization_config();
    config->samples.enabled=true;
    const auto dir=std::filesystem::path(root)/"build"/("runtime-log-"+std::to_string(getpid()));
    config->samples.output_directory=dir.string();config->samples.max_total_bytes=8<<20;
    config->samples.max_buffer_bytes=8<<20;config->samples.max_buffer_frames=4;config->samples.max_events=4;
    config->session=data::SessionMetadata{};config->session->session_key="runtime_synthetic";
    config->session->split=data::DatasetSplit::validation;
    check(processor.prepare_assets(*config).empty(),"runtime prepares bounded sampling at startup");
    runtime::FrameRequest request;request.config=config;request.frame=make_frame(1,1000);
    request.frame.timing.clock_mapping_key="synthetic";
    request.original_image=std::make_shared<const cv::Mat>(cv::Mat(1080,1440,CV_8UC3,cv::Scalar::all(0)));
    request.processing_time=request.frame.timing.image_time;
    const auto result=processor.process(request);
    check(result.debug && result.debug->weights_key==detector.roi_capabilities().definition.weights_key &&
      result.debug->timings.detection_total && result.debug->timings.tracker && result.debug->image_age,
      "actual FrameProcessor records actual weights and measured stages and age");
    processor.flush_samples();
    const auto duplicate=processor.process(request);
    check(duplicate.debug && duplicate.feedback.skipped,"skipped runtime frames retain their own rejection log");
    processor.flush_samples();
    std::uint64_t bytes=0;bool logged=false;
    for(const auto & entry:std::filesystem::directory_iterator(dir)){
      bytes+=entry.file_size();if(entry.path().extension()==".json"){
        const auto metadata=YAML::LoadFile(entry.path().string());
        logged=metadata["debug"]["weights_key"].as<std::string>()==detector.roi_capabilities().definition.weights_key;
      }
    }
    check(logged && bytes==processor.sample_statistics().disk_bytes && bytes<=config->samples.max_total_bytes,
      "explicit flush persists real runtime log with original image under the combined byte limit");
    std::filesystem::remove_all(dir);
  } else if (probe == "control_binding") {
    runtime::ControlInput input;input.frame=make_frame(2,1016);input.eligibility=full_eligibility();
    input.frame.pose.image_reference_time=input.frame.timing.image_time;
    input.frame.pose.time_error_bound=core::Seconds{.001};input.frame.timing.clock_mapping_key="synthetic";
    input.feedback.key=input.frame.key;input.feedback.image_time=input.frame.timing.image_time;
    input.feedback.target_generation=1;input.feedback.formal_commit_count=1;
    input.feedback.last_accepted_observation_time=input.frame.timing.image_time;
    auto & e=input.estimate.emplace();e.model=make_initialization_config().model_rules[0].model;
    e.source_frame=input.frame.key;e.target_generation=1;e.state_time=input.frame.timing.image_time;
    e.last_accepted_observation_time=e.state_time;e.calibration_key="standard3";e.initialization=core::Initialization::valid;
    e.mean.values[0]=6;e.mean.values[8]=.35;for(int i=0;i<11;++i)e.covariance[i][i]=.01;
    runtime::ControlPolicy policy;policy.maximum_observation_age=core::Seconds{.08};
    check(runtime::evaluate_control_input(input,make_context(),policy).allow_shoot_evaluation,"current committed bound state is eligible");
    auto changed=input;changed.output_time=e.state_time+std::chrono::milliseconds(100);
    check(!runtime::evaluate_control_input(changed,make_context(),policy).allow_aim,"output time age is enforced after processing delay");
    changed=input;++changed.feedback.target_generation;
    check(!runtime::evaluate_control_input(changed,make_context(),policy).allow_aim,"old target generation cannot borrow fresh permission");
    changed=input;changed.estimate->state_time-=std::chrono::milliseconds(1);
    check(!runtime::evaluate_control_input(changed,make_context(),policy).allow_aim,"unpropagated state is rejected");
    changed=input;changed.estimate->calibration_key="other";
    check(!runtime::evaluate_control_input(changed,make_context(),policy).allow_aim,"calibration drift is rejected");
    core::FramePolicy frame_policy;frame_policy.max_processing_age=core::Seconds{.08};
    input.feedback.state_update_permitted=true;input.feedback.executed_mode=roi::DetectionMode::full_search;
    input.output_time=input.frame.timing.image_time;
    check(runtime::allow_recovery_control(input,frame_policy),"reliable pose permits lost-target search");
    auto bad=input;bad.frame.pose.quality=core::PoseQuality::unavailable;
    check(!runtime::allow_recovery_control(bad,frame_policy),"bad pose cannot regain control through omniperception");
    bad=input;bad.frame.pose.q_imubody_to_imuabs_wxyz={0,0,0,0};
    check(!runtime::allow_recovery_control(bad,frame_policy),
      "verified label cannot authorize recovery with zero quaternion");
    bad=input;bad.output_time+=std::chrono::seconds(1);
    check(!runtime::allow_recovery_control(bad,frame_policy),"expired frame cannot regain control through omniperception");
  } else if (probe == "sample_clip") {
    const auto dir=std::filesystem::path(root)/"build"/("samples-clip-"+std::to_string(getpid()));
    std::filesystem::create_directories(dir);
    roi::SampleConfig config;config.enabled=true;config.output_directory=dir.string();
    config.max_total_bytes=100000;config.max_events=1;config.max_buffer_bytes=100000;config.max_buffer_frames=10;
    config.pre_event_duration=core::Seconds{.1};config.post_event_duration=core::Seconds{.1};
    data::SessionMetadata session;session.session_key="clip";session.split=data::DatasetSplit::validation;
    std::uint64_t written=0;
    {
      roi::SampleCollector collector(config,session);cv::Mat image(20,20,CV_8UC3,cv::Scalar::all(0));
      for(int i=1;i<=3;++i){roi::DebugRecord record;record.frame=make_frame(i,1000+i*16);
        roi::DetectionFrame detection;detection.key=record.frame.key;
        detection.executed_mode=i==2?roi::DetectionMode::full_search:roi::DetectionMode::skip;
        collector.consider(image,detection,record);}
      collector.flush();const auto stats=collector.statistics();written=stats.disk_bytes;
      check(stats.saved_events==1,"pre/current/post frames share one reserved event");
      std::uint64_t disk=0,png=0;for(const auto & e:std::filesystem::directory_iterator(dir)){disk+=e.file_size();if(e.path().extension()==".png")++png;}
      check(png==3 && disk==written && disk<=config.max_total_bytes,"clip saves pre/post original frames and counts ALL metadata bytes");
    }
    {roi::SampleCollector restarted(config,session);check(restarted.statistics().disk_bytes==written && restarted.statistics().saved_events==1,
      "restart reconstructs prior owned disk/event budget");}
    std::filesystem::remove_all(dir);
  } else if (probe == "armor") {
    const std::vector<cv::Point2f> pts{{600,400},{640,400},{640,420},{600,420}};
    const Armor v11(10, 0.95f, cv::Rect(600,400,40,20), pts);
    const Armor v5(1, 3, 0.95f, cv::Rect(600,400,40,20), pts);
    std::printf("constructor inputs: confidence=0.95, class_id=10; actual v11 confidence=%g class_id=%d; v5 confidence=%g\n", v11.confidence, v11.class_id, v5.confidence);
    check(v11.confidence > 0.94 && v11.class_id == 10 && v5.confidence > 0.94, "constructors preserve explicit class/confidence");
    const Armor a(10,.95f,cv::Rect(600,400,40,20),pts,cv::Point2f(1,2));
    const Armor b(1,3,.95f,cv::Rect(600,400,40,20),pts,cv::Point2f(1,2));
    check(a.class_id==10 && a.confidence>.94 && b.confidence>.94,"ROI constructor overloads preserve explicit inputs");
    YOLO detector(cpu_config(root));
    cv::Mat output = cv::Mat::zeros(1,22,CV_32F);
    const float values[]{600,400,600,420,640,420,640,400};
    for (int i=0;i<8;++i) output.at<float>(0,i)=values[i];
    output.at<float>(0,8)=10;
    output.at<float>(0,10)=10;  // red
    output.at<float>(0,16)=10;  // number 3
    cv::Mat image(1080,1440,CV_8UC3,cv::Scalar::all(0));
    auto detections = detector.postprocess(1.0,output,image,0);
    std::printf("real v5 postprocess on one high confidence valid candidate: %zu armors\n",detections.size());
    check(detections.size()==1,"a valid high confidence candidate survives production postprocess");
  } else if (probe == "timing") {
    core::TimingCalibration cal;
    cal.camera_receive_minus_exposure = core::Seconds{0.008};
    cal.imu_receive_minus_sample = core::Seconds{0.003};
    cal.image_time_error_bound = core::Seconds{0.001};
    cal.imu_time_error_bound = core::Seconds{0.001};
    cal.evidence_key = "synthetic_calibration";
    const core::TimePoint captured{std::chrono::milliseconds(100)};
    const core::TimePoint consumed{std::chrono::milliseconds(130)};
    const auto t = core::make_frame_timing(captured,consumed,core::TimestampMeaning::host_sdk_return,cal);
    const auto q = core::make_imu_query(t,cal,core::TimePolicy::require_verified);
    std::printf("capture SDK return=100ms, dequeued=130ms, dc=8ms di=3ms; actual image=%gms query=%gms residual_bound=%gms\n",core::Seconds(t.image_time.time_since_epoch()).count()*1000,core::Seconds(q->imu_host_query_time.time_since_epoch()).count()*1000,q->residual_time_error_bound->count()*1000);
    check(t.image_time==core::TimePoint{std::chrono::milliseconds(92)},"queue delay does not move exposure time");
    check(std::abs(q->residual_time_error_bound->count()-0.002)<1e-12,"known offset is not residual calibration error");
    cal.imu_time_error_bound.reset();
    const auto partial=core::make_imu_query(core::make_frame_timing(captured,consumed,
      core::TimestampMeaning::host_sdk_return,cal),cal,core::TimePolicy::require_verified);
    check(partial && !partial->residual_time_error_bound,"one unknown calibration error leaves joint alignment error unknown");
  } else if (probe == "shoot_mode") {
    const auto now = std::chrono::steady_clock::now();
    Armor armor(10,0.95f,cv::Rect{600,400,40,20},std::vector<cv::Point2f>{{600,400},{640,400},{640,420},{600,420}});
    armor.xyz_in_world = {6,0,0.2};
    armor.ypr_in_world = {0,0,0};
    std::list<Target> targets{Target(armor,now,0.35,3,Eigen::VectorXd::Constant(11,0.01))};
    Aimer aimer(root+"/configs/sentry.yaml");
    Shooter shooter(root+"/configs/sentry.yaml");
    runtime::ControlInput input; input.frame.key={1,1}; input.frame.timing.image_time=now;
    runtime::ControlEligibility permission; permission.key={1,1}; permission.allow_aim=true;
    runtime::ControlEnvironment env; env.bullet_speed_m_s=25; env.predict_to_now=false;
    for(const auto mode : {io::left_shoot,io::right_shoot,io::both_shoot}) {
      env.shoot_mode_key=io::SHOOT_MODES.at(mode);
      const auto actual=runtime::evaluate_and_gate_control(aimer,shooter,targets,input,permission,env);
      const auto expected=aimer.aim(targets,now,25,mode,false);
      check(std::abs(actual.yaw-expected.yaw)<1e-12 && std::abs(actual.pitch-expected.pitch)<1e-12,
        "runtime preserves left/right/both barrel offsets using actual ShootMode overload");
    }
  } else if (probe == "decoder_ids") {
    auto output=v5_output(2);
    const auto decoded=roi::decode_yolov5_output(output,{1,1});
    std::printf("two real decoded anchor IDs = %llu,%llu\n",(unsigned long long)decoded.detections[0].id,(unsigned long long)decoded.detections[1].id);
    check(decoded.detections[0].id!=0 && decoded.detections[1].id!=0 && decoded.detections[0].id!=decoded.detections[1].id,"production decoder assigns unique nonzero IDs usable by observation builder");
    const auto v11 = roi::decode_yolo11_output(cv::Mat::zeros(48,2,CV_32F), {1,1});
    check(v11.detections.size()==2 && v11.detections[0].id!=0 && v11.detections[1].id!=0 &&
      v11.detections[0].id!=v11.detections[1].id,
      "v11 channel-first decoder also assigns nonzero unique anchor identities");
  } else if (probe == "postprocess_contract") {
    YOLO detector(cpu_config(root));
    auto frame=make_frame(1,1000); frame.original_size={640,640};
    auto transform=identity_transform(frame.key); transform.original_size={640,640}; transform.crop={0,0,640,640};
    cv::Mat image(640,640,CV_8UC3,cv::Scalar::all(0));
    auto output=v5_output(2);
    auto decoded=roi::decode_yolov5_output(output,frame.key);
    auto result=detector.finish_decoded_frame(decoded,transform,image,observation::CornerRefinementPolicy::detector_only);
    std::printf("model pool completion keeps %zu coincident high-score anchors\n",result.armors.size());
    check(result.armors.size()==1,"production model pool completion applies NMS");
    output=v5_output(1,-10);
    decoded=roi::decode_yolov5_output(output,frame.key);
    result=detector.finish_decoded_frame(decoded,transform,image,observation::CornerRefinementPolicy::detector_only);
    std::printf("model pool completion keeps %zu candidates at confidence 0.000045\n",result.armors.size());
    check(result.armors.empty(),"production model pool completion rejects below configured confidence threshold");
  } else if (probe == "sample_budget") {
    const auto dir=std::filesystem::path(root)/"build/review-dec04-probes"/("samples_"+std::to_string(getpid()));
    std::filesystem::create_directories(dir);
    const auto existing=dir/"synthetic_review_1_1.png";
    {std::ofstream out(existing);out<<"existing user asset";}
    roi::SampleConfig config; config.enabled=true;config.output_directory=dir.string();
    config.max_total_bytes=1<<20;config.max_events=1;config.max_buffer_bytes=1<<20;config.max_buffer_frames=10;
    data::SessionMetadata session;session.session_key="synthetic_review";session.split=data::DatasetSplit::validation;
    {
      roi::SampleCollector collector(config,session);
      const cv::Mat image(20,20,CV_8UC3,cv::Scalar::all(0));
      for(int id=1;id<=2;++id){roi::DebugRecord record;record.frame=make_frame(id,1000+id*1000);roi::DetectionFrame detection;detection.key=record.frame.key;detection.executed_mode=roi::DetectionMode::full_search;collector.consider(image,detection,record);}
      collector.flush();
      const auto stats=collector.statistics();
      std::ifstream in(existing);std::string text;std::getline(in,text);
      const bool preserved=text=="existing user asset";
      std::uintmax_t disk=0;for(const auto &entry:std::filesystem::directory_iterator(dir))disk+=entry.file_size();
      if (preserved) disk-=std::filesystem::file_size(existing); // exclude untouched user data
      std::printf("max_events=1, buffered two misses before flush: saved_events=%llu; accounted bytes=%llu actual bytes=%llu\n",(unsigned long long)stats.saved_events,(unsigned long long)stats.disk_bytes,(unsigned long long)disk);
      check(stats.saved_events<=1,"event limit also covers pending events at flush");
      check(stats.disk_bytes==disk,"total disk accounting includes metadata");
      check(preserved,"collector never overwrites preexisting files");
    }
    std::filesystem::remove_all(dir);
  } else if (probe == "switched_target") {
    Target target;
    observation::InitializationCandidate candidate;
    candidate.transaction.key={1,1};candidate.transaction.image_time=make_frame(1,1000).timing.image_time;candidate.transaction.kind=core::CommitKind::initialization;
    candidate.transaction.calibration_key="standard3";candidate.transaction.geometry_catalog_revision="synthetic-catalog-rev-1";
    candidate.estimate.model=make_initialization_config().model_rules[0].model;
    auto &s=candidate.estimate;s.initialization=core::Initialization::valid;s.source_frame={1,1};s.state_time=candidate.transaction.image_time;s.last_accepted_observation_time=s.state_time;s.calibration_key="standard3";
    s.mean.values[0]=6;s.mean.values[6]=kPi;s.mean.values[8]=0.35;
    for(std::size_t i=0;i<core::state_dimension;++i)s.covariance[i][i]=0.01;
    candidate.consumed_observation_ids={1};
    check(TargetTransactionProbe::initialize(target,candidate).state_written,"setup really initializes production target");
    const auto next=make_frame(2,1016);auto prior=core::propagate_estimate(*target.kinematic_snapshot().estimate,next.timing.image_time);
    observation::AcceptedObservationBatch accepted;accepted.key=next.key;accepted.image_time=next.timing.image_time;accepted.prior_state_time=prior.estimate->state_time;accepted.target_generation=target.commit_cursor().target_generation;accepted.geometry_catalog_revision="synthetic-catalog-rev-1";
    observation::AcceptedMatch match;match.observation_id=2;match.model_index=1;
    const auto pose=core::enumerate_model_armors(*prior.estimate)[1];
    const auto &xyz=pose.center_world_m;
    match.pose.measurement={std::atan2(xyz[1],xyz[0]),std::atan2(xyz[2],std::hypot(xyz[0],xyz[1])),std::sqrt(xyz[0]*xyz[0]+xyz[1]*xyz[1]+xyz[2]*xyz[2]),pose.yaw_rad};
    for(int i=0;i<4;++i)match.measurement_R[i][i]=0.01;
    accepted.matches.push_back(match);
    auto context=candidate.transaction;context.key=next.key;context.image_time=next.timing.image_time;context.expected=target.commit_cursor();context.kind=core::CommitKind::measurement;
    const auto receipt=TargetTransactionProbe::measure(target,context,*prior.estimate,accepted);
    check(receipt.state_written,"real production measurement commit accepts model index 1");
    std::printf("measurement committed=%d, accepted model_index=1; target.jumped=%d last_id=%d\n",receipt.state_written,target.jumped,target.last_id);
    check(target.jumped && target.last_id==1,"a committed plate switch updates fields consumed by real Aimer");
    Aimer aimer(root+"/configs/standard3.yaml");
    const auto switched=aimer.aim({target},next.timing.image_time,25,false);
    auto unrecognized=target;unrecognized.jumped=false;
    const auto fallback=aimer.aim({unrecognized},next.timing.image_time,25,false);
    check(switched.control!=fallback.control || std::abs(switched.yaw-fallback.yaw)>1e-6,
      "actual aim after corrected switch no longer blindly uses armor zero");
    const auto revision=target.commit_cursor().state_revision;
    context.key.frame_id=3;context.expected.state_revision=0;
    const auto rejected=TargetTransactionProbe::measure(target,context,*prior.estimate,accepted);
    check(!rejected.state_written && target.last_id==1 && target.jumped &&
      target.commit_cursor().state_revision==revision,"failed transaction leaves switch metadata and state untouched");
  } else if (probe == "prediction_control") {
    runtime::ControlInput input;input.frame=make_frame(2,1016);input.eligibility=full_eligibility();input.feedback.key=input.frame.key;input.feedback.image_time=input.frame.timing.image_time;input.feedback.formal_commit_count=1;input.feedback.formal_prediction_count=1;input.feedback.target_generation=1;input.feedback.tracker_state="temp_lost";
    auto &s=input.estimate.emplace();s.initialization=core::Initialization::valid;s.state_time=input.frame.timing.image_time;s.last_accepted_observation_time=make_frame(1,1000).timing.image_time;s.model=make_initialization_config().model_rules[0].model;s.source_frame=input.frame.key;s.target_generation=1;s.calibration_key="standard3";
    s.mean.values[0]=6;s.mean.values[8]=0.35;for(int i=0;i<11;++i)s.covariance[i][i]=0.01;
    runtime::ControlPolicy policy;policy.allow_prediction_only=false;policy.maximum_observation_age=core::Seconds{0.08};
    const auto permission=runtime::evaluate_control_input(input,make_context(),policy);
    std::printf("prediction-only frame with allow_prediction_only=false: aim=%d shoot=%d fresh=%d\n",permission.allow_aim,permission.allow_shoot_evaluation,permission.has_fresh_measurement);
    check(!permission.allow_aim && !permission.allow_shoot_evaluation,"explicit policy forbids control on a prediction-only miss");
  } else if (probe == "ros_position") {
    Solver solver(root+"/configs/standard3.yaml"); Tracker tracker(root+"/configs/standard3.yaml",solver);
    auto frame = make_frame(1,1000);
    auto corners = solver.reproject_armor(Eigen::Vector3d(6,0,0),kPi,ArmorType::small,ArmorName::three);
    std::list<Armor> armors{make_armor(11,corners)};
    const auto result = tracker.track_frame(armors,frame,full_eligibility(),make_evidence(frame.key,11,corners),make_association_config(),make_context(),make_initialization_config(),{},identity_transform(frame.key));
    check(result.commit.state_written && result.targets && !result.targets->empty(),"synthetic pose really commits");
    omniperception::Decider decider(root+"/configs/sentry.yaml");
    const auto msg = decider.get_target_info(armors,*result.targets);
    std::printf("committed target at world x=6m, ROS data x=%g y=%g valid=%g id=%g\n",msg[0],msg[1],msg[2],msg[3]);
    check(std::hypot(msg[0],msg[1])>5.0,"published valid target has real solved gimbal position");
  }
  return g_failures == 0 ? 0 : 1;
}
