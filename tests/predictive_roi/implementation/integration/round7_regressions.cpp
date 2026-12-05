#define main fixture_main
#include "tests/predictive_roi/implementation/m05/m05_track_frame_transaction.cpp"
#undef main
#include "tasks/auto_aim/observation/localizer.hpp"
#include "tasks/auto_aim/runtime/frame_processor.hpp"
#include "tasks/omniperception/decider.hpp"
#include <openvino/openvino.hpp>
#include <openvino/opsets/opset13.hpp>
#include <openvino/pass/serialize.hpp>
#include <yaml-cpp/yaml.h>
#include <fstream>
#include "tasks/auto_aim/aimer.hpp"
#include "tasks/auto_aim/shooter.hpp"
#include "tasks/auto_aim/roi/predictor.hpp"
#include <filesystem>
#include <unistd.h>
#include "tasks/auto_aim/roi/uncertainty.hpp"
using namespace auto_aim;
int main() {
 const std::string root=M05_REPOSITORY_ROOT;
 const std::string work=root+"/build/round7-regressions-"+std::to_string(getpid());
 std::filesystem::create_directories(work);
 Solver solver(root+"/configs/standard3.yaml");
 {
   auto yaml=YAML::LoadFile(root+"/configs/standard3.yaml");yaml["device"]="CPU";yaml["yolov5_model_path"]=root+"/assets/yolov5.xml";yaml["classify_model"]=root+"/assets/tiny_resnet.onnx";yaml["use_traditional"]=false;
   const auto path=work+"/cpu.yaml";{std::ofstream out(path);out<<yaml;}
   YOLO detector(path);Tracker tracker(path,solver);Aimer aimer(path);Shooter shooter(path);omniperception::Decider business(root+"/configs/sentry.yaml");
   runtime::FrameProcessor processor(detector,tracker,solver,business,aimer,shooter);
   auto config=std::make_shared<runtime::RuntimeConfig>();config->pipeline.profile=core::ExecutionProfile::corrected_baseline;
   config->pipeline.association=make_association_config();config->pipeline.revision="synthetic_round7";
   config->pipeline.frame_policy.max_pose_age=core::Seconds{5};config->pipeline.frame_policy.max_processing_age=core::Seconds{5};config->pipeline.frame_policy.max_alignment_error=core::Seconds{.003};
   for(const auto & issue:runtime::validate_runtime_config(*config,detector.roi_capabilities()))std::printf("CONFIG %s %s\n",issue.field.c_str(),issue.message.c_str());check(runtime::validate_runtime_config(*config,detector.roi_capabilities()).empty(),"duplicate-frame fixture has valid runtime configuration");
   processor.prepare_assets(*config);
   runtime::FrameRequest req;req.config=config;req.original_image=std::make_shared<cv::Mat>(1080,1440,CV_8UC3,cv::Scalar::all(0));
   req.frame=make_frame(1,1000);req.frame.timing.image_time=core::Clock::now();req.frame.timing.clock_mapping_key="synthetic_calibration";req.frame.pose.image_reference_time=req.frame.timing.image_time;req.frame.pose.time_error_bound=core::Seconds{.001};req.processing_time=core::Clock::now();
   auto first=processor.process(req);check(!first.feedback.skipped && tracker.state()=="lost","real processor handles first valid frame and remains lost");
   auto output_input=[&](const runtime::ProcessedFrame & result) {
     runtime::ControlInput input;input.frame=req.frame;input.eligibility=result.eligibility;
     input.feedback=result.feedback;input.estimate=result.estimate;input.output_time=core::Clock::now();
     return input;
   };
   auto accepted_input=output_input(first);
   check(runtime::allow_recovery_control(accepted_input,config->pipeline.frame_policy),
     "actual accepted lost frame permits normal auxiliary-camera recovery");
   auto expired=accepted_input;expired.output_time=req.frame.timing.image_time+std::chrono::seconds(6);
   check(!runtime::allow_recovery_control(expired,config->pipeline.frame_policy),
     "output-time recheck revokes recovery after auxiliary inference delay");

   req.processing_time=core::Clock::now();auto duplicate=processor.process(req);
   check(duplicate.feedback.skipped && !duplicate.command.control,"real processor skips repeated frame and clears its command");
   const bool recovery=tracker.state()=="lost" && runtime::allow_recovery_control(req.frame,config->pipeline.frame_policy,core::Clock::now());
   std::printf("SKIPPED_RECOVERY skipped=%d reason=%d recovery_permitted=%d\n",duplicate.feedback.skipped,int(duplicate.control.reason),recovery);
   check(!recovery,"sentry's recovery permission must not reopen a frame already rejected as duplicate");
   auto rejected_input=output_input(duplicate);
   check(!duplicate.eligibility.allow_detection &&
     duplicate.eligibility.detection_issue==core::FrameIssue::duplicate_frame &&
     !runtime::allow_recovery_control(rejected_input,config->pipeline.frame_policy),
     "real duplicate result inherits sequence rejection into recovery at send time");
   // Re-evaluation using an empty sequence alone would permit this frame. The
   // original decision and skipped feedback each independently prevent reopening.
   auto forged=rejected_input;forged.eligibility=accepted_input.eligibility;
   check(!runtime::allow_recovery_control(forged,config->pipeline.frame_policy),"skipped feedback cannot be bypassed with a fresh timing-only decision");
   forged=accepted_input;forged.eligibility=rejected_input.eligibility;
   check(!runtime::allow_recovery_control(forged,config->pipeline.frame_policy),"original sequence refusal survives borrowed non-skipped feedback");
   forged=accepted_input;++forged.feedback.key.frame_id;
   check(!runtime::allow_recovery_control(forged,config->pipeline.frame_policy),"recovery feedback must belong to this frame");
   forged=accepted_input;forged.feedback.image_time-=std::chrono::milliseconds(1);
   check(!runtime::allow_recovery_control(forged,config->pipeline.frame_policy),"recovery feedback must carry this image time");
   req.frame.key.frame_id=0;req.frame.timing.image_time-=std::chrono::milliseconds(1);
   req.frame.pose.image_reference_time=req.frame.timing.image_time;req.processing_time=core::Clock::now();
   auto unordered=processor.process(req);auto unordered_input=output_input(unordered);
   check(unordered.feedback.skipped && unordered.eligibility.detection_issue==core::FrameIssue::out_of_order_frame &&
     !unordered.command.control&&!runtime::allow_recovery_control(unordered_input,config->pipeline.frame_policy),
     "actual out-of-order frame stays rejected through recovery send-time checks");
   req.frame.key.frame_id=2;req.frame.timing.image_time=core::Clock::now();
   req.frame.pose.image_reference_time=req.frame.timing.image_time;req.processing_time=core::Clock::now();
   auto next=processor.process(req);
   check(!next.feedback.skipped&&runtime::allow_recovery_control(output_input(next),config->pipeline.frame_policy),
     "next legal lost frame can recover normally after duplicate/out-of-order skips");

 }
 {
   // Synthetic localizer: output a known rectangle in the ACTUAL resized canvas.
   auto input=std::make_shared<ov::opset13::Parameter>(ov::element::f32,ov::Shape{1,3,64,64});
   auto values=ov::opset13::Constant::create(ov::element::f32,ov::Shape{1,8},{8.f,8.f,56.f,8.f,56.f,20.f,8.f,20.f});
   auto model=std::make_shared<ov::Model>(ov::OutputVector{values},ov::ParameterVector{input});
   auto path=work+"/synthetic_localizer.xml";ov::serialize(model,path);
   observation::LocalizerAsset asset;asset.model_path=path;asset.input_size={64,64};asset.definition={"synthetic_localizer","synthetic_absolute_corners"};asset.output_layout_key="network_absolute";
   observation::PreparedKeypointLocalizer loc;auto ready=loc.prepare(asset);
   check(ready.compiled && ready.warmed_up,"synthetic coordinate model really prepared");
   observation::ImageDetections candidates;candidates.key={1,1};observation::ImageDetection d;d.id=1;d.geometry.box={500,200,1000,333};
   d.geometry.corners={{{500,200},{1500,200},{1500,533},{500,533}}};
   // 显式物理点必须与精修角点一起更新；旧检测标定不能冒充精修误差。
   for(int i=0;i<4;++i)d.physical_points.push_back({static_cast<std::uint32_t>(i),d.geometry.corners[i],true,{}});
   d.quality.error_calibration_key="detector_quality";
   for(auto & c:d.quality.calibrated_covariances)c=observation::Covariance2{{{{4,0}},{{0,4}}}};
   candidates.detections.push_back(d);
   cv::Mat image(1000,2000,CV_8UC3,cv::Scalar(0,0,0));auto result=loc.refine(image,candidates,1);
   std::printf("LOCALIZER inference=%u rejected=%zu\n",result.inference_count,result.rejected.size());
   check(result.inference_count==1 && result.rejected.empty(),"synthetic coordinate model really executes");
   const auto & refined=result.detections.detections[0];
   // Crop x=[250,1750), y=[116,617), resized size=64x21. y must use 21/501.
   double actual=refined.geometry.corners[2].y;
   double expected=116.0+20.0*501.0/21.0;
   std::printf("LOCALIZER_RESTORE actual_y=%.10f expected_y=%.10f error_px=%.10f\n",actual,expected,actual-expected);
   check(std::abs(actual-expected)<1e-6,"localizer must restore with actual per-axis integer resize factors");
   check(refined.input_transform.has_value() &&
     refined.input_transform->network_size.width==64 && refined.input_transform->network_size.height==64 &&
     refined.input_transform->crop.x==250 && refined.input_transform->crop.y==116 &&
     refined.input_transform->crop.width==1500 && refined.input_transform->crop.height==501 &&
     refined.input_transform->key.stream_epoch==candidates.key.stream_epoch &&
     refined.input_transform->key.frame_id==candidates.key.frame_id,
     "localizer carries its own per-observation input transform and provenance");
   check(refined.physical_points.size()==4 &&
     std::abs(refined.physical_points[0].position.x-refined.geometry.corners[0].x)<1e-9 &&
     std::abs(refined.physical_points[0].position.y-refined.geometry.corners[0].y)<1e-9,
     "explicit physical points are replaced by the refined pixels, not left authoritative");
   check(refined.quality.error_calibration_key.empty() &&
     !refined.quality.calibrated_covariances[0].has_value() &&
     !refined.physical_points[0].calibrated_covariance.has_value(),
     "detector calibration cannot claim to describe refined corners");
   check(result.detections.definition.weights_key=="synthetic_localizer" &&
     result.detections.definition.keypoint_definition_key=="synthetic_absolute_corners",
     "refined batch switches to the localizer definition");
   // 端到端：真实 FrameProcessor 中局部模型 64×64、主检测器 640×640。
   // 精修后的 Armor 点/中心/框/归一化必须来自同一份结果；质量记录必须绑定
   // 局部模型的真实变换，而不是主检测器的 640×640。
   auto det_input=std::make_shared<ov::opset13::Parameter>(ov::element::f32,ov::Shape{1,3,640,640});
   std::vector<float> row(22,0);
   const float det_points[8]={160,64,160,170.56f,480,170.56f,480,64};
   for(int i=0;i<8;++i)row[i]=det_points[i];
   row[8]=10;row[9]=10;row[16]=10;
   auto det_out=ov::opset13::Constant::create(ov::element::f32,ov::Shape{1,1,22},row);
   auto det_model=std::make_shared<ov::Model>(ov::OutputVector{det_out},ov::ParameterVector{det_input});
   const auto det_path=work+"/synthetic_detector.xml";ov::serialize(det_model,det_path);
   auto yaml=YAML::LoadFile(root+"/configs/standard3.yaml");
   yaml["device"]="CPU";yaml["yolov5_model_path"]=det_path;
   yaml["classify_model"]=root+"/assets/tiny_resnet.onnx";yaml["use_traditional"]=false;
   const auto config_path=work+"/synthetic_detector.yaml";{std::ofstream file(config_path);file<<yaml;}
   YOLO det(config_path);Solver frame_solver(config_path);Tracker frame_tracker(config_path,frame_solver);
   Aimer frame_aimer(config_path);Shooter frame_shooter(config_path);
   omniperception::Decider frame_decider(root+"/configs/sentry.yaml");
   runtime::FrameProcessor processor(det,frame_tracker,frame_solver,frame_decider,frame_aimer,frame_shooter);
   auto cfg=std::make_shared<runtime::RuntimeConfig>();
   cfg->pipeline.profile=core::ExecutionProfile::corrected_baseline;
   cfg->pipeline.association=make_association_config();cfg->pipeline.revision="round7_localizer_e2e";
   cfg->pipeline.frame_policy.max_pose_age=core::Seconds{5};
   cfg->pipeline.frame_policy.max_processing_age=core::Seconds{5};
   cfg->pipeline.frame_policy.max_alignment_error=core::Seconds{.003};
   cfg->pipeline.geometry=make_context();
   cfg->pipeline.geometry.catalog.definitions[0].compatible_observation=asset.definition;
   cfg->initialization=make_initialization_config();
   cfg->initialization.model_rules[0].model.geometry.compatible_observation=asset.definition;
   cfg->pipeline.localizer.enabled=true;cfg->pipeline.localizer.asset=asset;
   cfg->pipeline.localizer.maximum_inferences_per_frame=1;
   cfg->samples.enabled=true;cfg->samples.pre_event_duration=core::Seconds{0};
   cfg->samples.post_event_duration=core::Seconds{0};cfg->samples.output_directory=work+"/samples";
   cfg->samples.max_total_bytes=8<<20;cfg->samples.max_buffer_bytes=8<<20;
   cfg->samples.max_buffer_frames=4;cfg->samples.max_events=4;
   cfg->session=data::SessionMetadata{};cfg->session->session_key="round7_localizer";
   cfg->session->split=data::DatasetSplit::validation;
   check(runtime::validate_runtime_config(*cfg,det.roi_capabilities()).empty(),
     "64x64 localizer + 640x640 detector runtime config is valid");
   check(processor.prepare_assets(*cfg).empty(),
     "real runtime prepares the synthetic 64x64 localizer and 640x640 detector");
   cv::Mat e2e_image(1000,2000,CV_8UC3,cv::Scalar::all(0));
   runtime::FrameRequest request;request.config=cfg;
   request.original_image=std::make_shared<cv::Mat>(e2e_image);
   request.frame=make_frame(1,1000);request.frame.original_size={2000,1000};
   request.frame.timing.clock_mapping_key="round7";
   request.frame.pose.image_reference_time=request.frame.timing.image_time;
   request.processing_time=request.frame.timing.image_time;
   auto processed=processor.process(request);
   check(!processed.armors.empty()&&processed.feedback.localizer_inference_count==1,
     "real FrameProcessor executes the localizer exactly once");
   if(!processed.armors.empty()) {
     const auto & armor=processed.armors.front();
     cv::Point2f mean(0,0);for(const auto & p:armor.points)mean+=p*.25f;
     check(std::abs(mean.x-armor.center.x)<1e-3&&std::abs(mean.y-armor.center.y)<1e-3,
       "refined Armor center is the mean of its final points, not the old detector center");
     check(std::abs(armor.center_norm.x-mean.x/2000.0)<1e-6&&
       std::abs(armor.center_norm.y-mean.y/1000.0)<1e-6,
       "refined Armor normalized center uses the original image size");
     check(armor.box.x>=437&&armor.box.x<=438&&armor.box.y>=306&&armor.box.y<=307&&
       armor.box.width>=1124&&armor.box.width<=1126&&
       armor.box.height>=285&&armor.box.height<=287,
       "refined Armor box is derived from the same final corners");
   }
   check(processed.debug.has_value()&&!processed.debug->quality_records.empty()&&
     processed.debug->quality_records.front().transform.network_size.width==64&&
     processed.debug->quality_records.front().transform.network_size.height==64&&
     processed.debug->quality_records.front().transform.crop.width==1500&&
     processed.debug->quality_records.front().transform.crop.height==501,
     "quality provenance binds the localizer's own 64x64 transform, not the detector's");
   // 校准噪声资产必须按局部模型的真实 64×64 网络绑定；640 档错配必须拒绝。
   if(processed.debug&&!processed.debug->quality_records.empty()) {
     const auto & quality=processed.debug->quality_records.front();
     observation::NoiseModelPayload payload;
     payload.model_key="round7_R";payload.evidence_key="synthetic_only";
     payload.model_form="gaussian_measurement_covariance";payload.model_version="v1";
     payload.applicability="synthetic_localizer";
     payload.measurement_order="yaw,pitch,distance,armor_yaw";
     payload.covariance_frame="measurement_ypda";payload.units="rad,m";
     for(int i=0;i<4;++i)payload.measurement_covariance[i][i]=.01;
     for(int network_size:{64,640}) {
       observation::NoiseCalibrationAsset calibration;
       calibration.calibration_key="round7_R";calibration.independent_dataset_key="synthetic_fixture";
       calibration.definition=asset.definition;calibration.network_size={network_size,network_size};
       calibration.independently_validated=true;calibration.payload=payload;
       observation::NoiseConfig noise;noise.calibrated_noise_enabled=true;noise.assets={calibration};
       observation::PoseHypothesis pose;pose.observation_id=quality.observation_id;
       pose.geometry_key=quality.geometry_key;pose.measurement={0,0,1,0};
       pose.minimum_corner_depth_m=1;pose.reprojection_error_px=0;
       const bool bound=observation::bind_noise_calibration(pose,quality,noise);
       const auto decision=observation::choose_measurement_noise(pose,quality,noise);
       if(network_size==64)check(bound&&decision.used_calibration,
         "calibration asset matching the localizer's real 64x64 network is accepted");
       else check(!bound&&!decision.used_calibration,
         "calibration asset with the detector's 640x640 size is rejected for localizer output");
     }
   }
   processor.flush_samples();

 }
 {
   auto frame=make_frame(1,1000);auto config=roi::load_config(root+"/configs/predictive_roi.review.yaml");config.enabled=true;
   check(roi::validate_config(config).empty(),"edge crop fixture has a valid enabled ROI config");
   roi::ProjectionResult projection;projection.key=frame.key;projection.reason=roi::Reason::none;roi::ProjectedArmor armor;
   armor.support_points={{0,100},{1,100},{1,101},{0,101}};projection.candidates.push_back(armor);
   auto bounds=roi::build_roi_bounds(projection,frame,core::Seconds{0},config);
   std::printf("EDGE_MIN_CROP valid=%d size=%dx%d configured=%dx%d\n",bool(bounds.crop),bounds.crop?bounds.crop->width:0,bounds.crop?bounds.crop->height:0,config.min_crop_size->width,config.min_crop_size->height);
   check(!bounds.crop || (bounds.crop->width>=config.min_crop_size->width && bounds.crop->height>=config.min_crop_size->height),"ROI minimum dimensions still apply after clipping at image edge");
 }
 {
   // Execute two explicit synthetic OpenVINO models (absolute/normalized) on
   // known odd and clipped windows. Expected integer sizes are independent.
   struct Window { core::PixelBox box; cv::Size image; cv::Rect crop; cv::Size resized; };
   const std::vector<Window> windows={
     {{500,200,1000,333},{2000,1000},{250,116,1500,501},{64,21}},
     {{100,100,101,35},{2000,1000},{74,91,153,53},{64,22}},
     {{0,0,101,35},{2000,1000},{0,0,127,44},{64,22}},
     {{1899,965,101,35},{2000,1000},{1873,956,127,44},{64,22}},
     {{200,500,333,1000},{1000,2000},{116,250,501,1500},{21,64}}
   };
   for(bool normalized:{false,true}) {
     auto input=std::make_shared<ov::opset13::Parameter>(ov::element::f32,ov::Shape{1,3,64,64});
     std::vector<float> coordinates={4,4,16,4,16,16,4,16};
     if(normalized)for(auto & value:coordinates)value/=64.f;
     auto values=ov::opset13::Constant::create(ov::element::f32,ov::Shape{1,8},coordinates);
     auto model=std::make_shared<ov::Model>(ov::OutputVector{values},ov::ParameterVector{input});
     auto path=work+(normalized?"/normalized.xml":"/absolute.xml");ov::serialize(model,path);
     observation::LocalizerAsset asset;asset.model_path=path;asset.input_size={64,64};
     asset.definition={"synthetic_round7_localizer","synthetic_four_corners"};
     asset.output_layout_key=normalized?"normalized":"network_absolute";
     observation::PreparedKeypointLocalizer localizer;auto ready=localizer.prepare(asset);
     check(ready.compiled&&ready.warmed_up,"coordinate-restoration model really compiles and warms up");
     for(const auto & window:windows) {
       observation::ImageDetections evidence;evidence.key={7,1};observation::ImageDetection detection;detection.id=42;
       detection.geometry.box=window.box;evidence.detections.push_back(detection);
       cv::Mat image(window.image,CV_8UC3,cv::Scalar::all(0));auto restored=localizer.refine(image,evidence,1);
       check(restored.inference_count==1&&restored.rejected.empty(),"absolute/normalized odd or clipped window executes successfully");
       if(!restored.rejected.empty())continue;
       const auto & actual=restored.detections.detections[0];
       for(std::size_t i=0;i<4;++i) {
         const double x=(i==1||i==2)?16:4,y=i>=2?16:4;
         const double expected_x=window.crop.x+x*window.crop.width/window.resized.width;
         const double expected_y=window.crop.y+y*window.crop.height/window.resized.height;
         check(std::abs(actual.geometry.corners[i].x-expected_x)<1e-6&&
           std::abs(actual.geometry.corners[i].y-expected_y)<1e-6,
           "real model corner restores with independent realized x/y resize dimensions");
       }
       check(actual.id==42,"local refinement preserves observation identity");
     }
   }
 }
 {
   auto frame=make_frame(1,1000);
   auto config=roi::load_config(root+"/configs/predictive_roi.review.yaml");
   config.padding_ratio=0;config.min_padding_px=0;config.max_crop_area_ratio=1.;
   roi::UncertaintyConfig uncertainty;uncertainty.enabled=true;uncertainty.minimum_model_margin_px=0;
   roi::BoundaryAssessment assessment;assessment.key=frame.key;assessment.supports.push_back({});
   const std::vector<cv::Point> positions={{0,100},{1438,100},{100,0},{100,1078},{0,0},{1438,0},{0,1078},{1438,1078}};
   for(const auto minimum:{core::ImageSize{64,64},core::ImageSize{65,67}}) {
     config.min_crop_size=minimum;
     for(const auto & position:positions) {
       roi::ProjectionResult projection;projection.key=frame.key;
       roi::ProjectedArmor armor;const double x=position.x,y=position.y;
       armor.support_points={{x,y},{x+1,y},{x+1,y+1},{x,y+1}};projection.candidates.push_back(armor);
       auto bounds=roi::build_roi_bounds(projection,frame,core::Seconds{0},config);
       auto fits=[&](const roi::RoiBoundsResult & result) {
         return result.crop&&result.reason==roi::Reason::none&&result.crop->width>=minimum.width&&
           result.crop->height>=minimum.height&&result.crop->x>=0&&result.crop->y>=0&&
           result.crop->x+result.crop->width<=frame.original_size.width&&
           result.crop->y+result.crop->height<=frame.original_size.height&&
           result.crop->x<=x&&result.crop->y<=y&&result.crop->x+result.crop->width>x+1&&
           result.crop->y+result.crop->height>y+1;
       };
       check(fits(bounds),"G3 all edges/corners preserve minimum dimensions, support and image bounds");
       check(bounds.crop&&bounds.crop->width==minimum.width&&bounds.crop->height==minimum.height,
         "G3 expansion preserves exact even/odd minimum width and height");
       roi::RoiBoundsResult small;small.key=frame.key;small.crop=core::CropRect{position.x,position.y,1,1};
       for(double margin:{0.,8.}) {
         uncertainty.minimum_model_margin_px=margin;
         auto expanded=roi::expand_uncertain_bounds(small,projection,assessment,frame,false,config,uncertainty);
         check(fits(expanded),"G4 zero/nonzero-margin expansion obeys same edge and odd-minimum policy");
       }
     }
   }
   frame.original_size={63,63};config.min_crop_size=core::ImageSize{64,64};
   roi::ProjectionResult projection;projection.key=frame.key;roi::ProjectedArmor armor;
   armor.support_points={{10,10},{11,10},{11,11},{10,11}};projection.candidates.push_back(armor);
   auto too_small=roi::build_roi_bounds(projection,frame,core::Seconds{0},config);
   check(!too_small.crop&&too_small.reason==roi::Reason::invalid_roi,"G3 falls back when image cannot fit minimum dimensions");
   roi::RoiBoundsResult small;small.key=frame.key;small.crop=core::CropRect{10,10,1,1};
   auto expanded=roi::expand_uncertain_bounds(small,projection,assessment,frame,false,config,uncertainty);
   check(!expanded.crop&&expanded.reason==roi::Reason::invalid_roi,"G4 falls back when image cannot fit minimum dimensions");
   frame.original_size={1440,1080};config.max_crop_area_ratio=.000001;
   auto excessive=roi::build_roi_bounds(projection,frame,core::Seconds{0},config);
   check(!excessive.crop&&excessive.reason==roi::Reason::excessive_roi_area,"G3 translated minimum still obeys area budget");
   expanded=roi::expand_uncertain_bounds(small,projection,assessment,frame,false,config,uncertainty);
   check(!expanded.crop&&expanded.reason==roi::Reason::excessive_roi_area,"G4 translated minimum still obeys area budget");
 }
  {
   // 逐观测变换来源门控：合法同帧正例必须接受校准；错帧/损坏变换必须拒绝，
   // 且质量记录要保留原始错误帧/尺寸，不能用本帧批次变换洗白。
   auto full_transform=[](const core::FrameKey & key,int size) {
     roi::FrameTransform transform;transform.key=key;transform.original_size={1440,1080};
     transform.crop={0,0,1440,1080};transform.network_size={size,size};
     transform.resized_size={size,size*3/4};transform.scale_x=double(size)/1440.0;
     transform.scale_y=double(size*3/4)/1080.0;transform.pad_bottom=size/4;
     return transform;
   };
   auto make_noise=[](const core::ObservationDefinition & definition,int size) {
     observation::NoiseModelPayload payload;
     payload.model_key="provenance_R";payload.evidence_key="synthetic_only";
     payload.model_form="gaussian_measurement_covariance";payload.model_version="v1";
     payload.applicability="synthetic_provenance";
     payload.measurement_order="yaw,pitch,distance,armor_yaw";
     payload.covariance_frame="measurement_ypda";payload.units="rad,m";
     for(int i=0;i<4;++i)payload.measurement_covariance[i][i]=.001;
     observation::NoiseCalibrationAsset asset;
     asset.calibration_key="provenance_R";asset.independent_dataset_key="synthetic_fixture";
     asset.definition=definition;asset.network_size={size,size};
     asset.independently_validated=true;asset.payload=payload;
     observation::NoiseConfig noise;noise.calibrated_noise_enabled=true;noise.assets={asset};
     return noise;
   };
   Solver prov_solver(root+"/configs/standard3.yaml");
   const auto prov_corners=prov_solver.reproject_armor(
     Eigen::Vector3d(6,0,0),kPi,ArmorType::small,ArmorName::three);
   for(int scenario=0;scenario<4;++scenario) {
     Tracker tracker(root+"/configs/standard3.yaml",prov_solver);
     auto first=make_frame(1,1000);first.pose.image_reference_time=first.timing.image_time;
     auto ev1=make_evidence(first.key,1,prov_corners);std::list<Armor> a1{make_armor(1,prov_corners)};
     auto initialized=tracker.track_frame(a1,first,full_eligibility(),ev1,
       make_association_config(),make_context(),make_initialization_config(),{},
       full_transform(first.key,640));
     check(initialized.commit.state_written,"provenance fixture initializes through the real tracker");
     auto second=make_frame(2,1016);second.pose.image_reference_time=second.timing.image_time;
     auto ev2=make_evidence(second.key,2,prov_corners);std::list<Armor> a2{make_armor(2,prov_corners)};
     auto own=full_transform((scenario==1||scenario==3)?first.key:second.key,scenario==3?640:64);
     if(scenario==2){own.crop.width=0;own.scale_x=0;}
     ev2.detections[0].input_transform=own;
     auto noise=make_noise(ev2.definition,(scenario==1||scenario==3)?640:64);
     auto tracked=tracker.track_frame(a2,second,full_eligibility(),ev2,
       make_association_config(),make_context(),make_initialization_config(),noise,
       full_transform(second.key,640));
     bool calibrated=false;for(const auto & n:tracked.noise_decisions)calibrated|=n.used_calibration;
     check(calibrated==(scenario==0),scenario==0
       ?"valid same-frame localizer transform must still accept calibration R"
       :"stale or inconsistent per-observation transform must not authorize calibration R");
     const auto & quality=tracked.quality_records.front();
     check(quality.transform_source_valid==(scenario==0),
       "quality record marks stale/inconsistent transform source invalid");
     if(scenario==1||scenario==3) {
       check(quality.key.frame_id==first.key.frame_id&&
         quality.transform.network_size.width==(scenario==3?640:64),
         "invalid source keeps its original frame and network size instead of borrowing the batch transform");
     }
   }
  }
   {
   // U 参考路径：temp_lost 会保留旧 target，不能用“targets 非空”当成本帧找到目标。
   // 另一类装甲仍在画面中而旧目标正在 coast 时，必须报告本帧真实观测失败。
   Solver u_solver(root+"/configs/standard3.yaml");
   Tracker legacy(root+"/configs/standard3.yaml",u_solver);
   const auto corners=u_solver.reproject_armor(Eigen::Vector3d(6,0,0),kPi,ArmorType::small,ArmorName::three);
   for(int i=1;i<=5;++i){std::list<Armor> armors{make_armor(i,corners)};legacy.track(armors,core::TimePoint{std::chrono::milliseconds(1000+16*i)});}
   auto wrong=make_armor(6,corners);wrong.name=ArmorName::four;wrong.class_id=13;
   std::list<Armor> wrong_armors{wrong};
   auto retained=legacy.track(wrong_armors,core::TimePoint{std::chrono::milliseconds(1096)});
   std::printf("U_TRACKER_FOUND state=%s retained=%d observed=%d\n",legacy.state().c_str(),
     int(!retained.empty()),int(legacy.last_frame_found()));
   check(legacy.state()=="temp_lost"&&!retained.empty()&&!legacy.last_frame_found(),
     "U tracker exposes the real this-frame measurement instead of retained old targets");
  }
  std::filesystem::remove_all(work);
 std::printf("review round7: %d assertions, %d failures\n",g_checks,g_failures);
 return g_failures?1:0;
}
