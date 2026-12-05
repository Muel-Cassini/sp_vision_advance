#define main fixture_main
#include "tests/predictive_roi/implementation/m09/m09_async_frame_asset_binding.cpp"
#undef main
int main() {
 auto frame=make_frame(4,21); auto job=make_job(frame);
 auto_aim::core::ArmorGeometry asset;asset.compatible_observation={"legacy_yolo11_weights","yolo11_four_keypoints_sorted_v1"};
 job.geometry.catalog.definitions.push_back(asset);
 auto result=make_result(job);result.detections.definition={"different_weights","different_point_semantics"};
 auto reason=auto_aim::roi::validate_async_result_binding(result,job,frame.key);
 std::printf("WRONG_ASYNC_DEFINITION reason=%d\n",int(reason));
 check(reason!=auto_aim::roi::Reason::none,"async result with different weight and point definitions must be rejected");

 auto valid=make_result(job);
 check(auto_aim::roi::validate_async_result_binding(valid,job,frame.key)==auto_aim::roi::Reason::none,"matching frozen observation definition is accepted");
 for(int mismatch=0;mismatch<2;++mismatch){auto wrong=valid;
   if(mismatch==0)wrong.detections.definition.weights_key="wrong_weights";
   else wrong.detections.definition.keypoint_definition_key="wrong_points";
   check(auto_aim::roi::validate_async_result_binding(wrong,job,frame.key)!=auto_aim::roi::Reason::none,"weight and point definition mismatches are each rejected independently");}
 job.expected_definition={};
 check(auto_aim::roi::validate_async_result_binding(valid,job,frame.key)!=auto_aim::roi::Reason::none,"missing frozen definition is rejected instead of inferred from current geometry");
 std::printf("round5 async: %d checks %d failures\n",g_checks,g_failures);
 return g_failures?1:0;
}
