cmake_minimum_required(VERSION 3.16)
project(predictive_roi_framework_review LANGUAGES CXX)
# 仅接口编译，不依赖硬件库，不链接/调用尚无定义的算法。
enable_testing()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
get_filename_component(ROI_REPOSITORY_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../.." ABSOLUTE)

# 框架头文件（core/time_alignment.hpp 等）直接使用 Eigen 类型，因此
# Eigen 是框架自身的依赖，必须在这里传播，而不是靠各测试目标各自找到。
find_package(Eigen3 3.4 REQUIRED)
set(ROI_FRAMEWORK_HEADERS
  tasks/auto_aim/core/geometry.hpp
  tasks/auto_aim/core/frame.hpp
  tasks/auto_aim/core/estimate.hpp
  tasks/auto_aim/core/transaction.hpp
  tasks/auto_aim/core/time_alignment.hpp
  tasks/auto_aim/observation/types.hpp
  tasks/auto_aim/observation/association.hpp
  tasks/auto_aim/observation/initialization.hpp
  tasks/auto_aim/observation/quality.hpp
  tasks/auto_aim/observation/localizer.hpp
  tasks/auto_aim/data/session.hpp
  tasks/auto_aim/evaluation/replay.hpp
  tasks/auto_aim/runtime/tracking_result.hpp
  tasks/auto_aim/runtime/control.hpp
  tasks/auto_aim/runtime/frame_processor.hpp
  io/frame_delivery.hpp
  io/pose_history.hpp
  tasks/auto_aim/roi/types.hpp
  tasks/auto_aim/roi/config.hpp
  tasks/auto_aim/roi/frame_context.hpp
  tasks/auto_aim/roi/snapshot.hpp
  tasks/auto_aim/roi/predictor.hpp
  tasks/auto_aim/roi/scheduler.hpp
  tasks/auto_aim/roi/transform.hpp
  tasks/auto_aim/roi/network.hpp
  tasks/auto_aim/roi/uncertainty.hpp
  tasks/auto_aim/roi/resolution.hpp
  tasks/auto_aim/roi/pipeline.hpp
  tasks/auto_aim/roi/debug.hpp)
set(ROI_HEADER_SOURCES)
foreach(header IN LISTS ROI_FRAMEWORK_HEADERS)
  string(REPLACE "/" "_" token "${header}")
  set(source "${CMAKE_CURRENT_BINARY_DIR}/header_${token}.cpp")
  file(GENERATE OUTPUT "${source}" CONTENT "#include \"${header}\"\n")
  list(APPEND ROI_HEADER_SOURCES "${source}")
endforeach()
add_library(roi_framework_headers OBJECT contract_headers.cpp ${ROI_HEADER_SOURCES})
target_include_directories(roi_framework_headers PRIVATE "${ROI_REPOSITORY_ROOT}")
target_link_libraries(roi_framework_headers PRIVATE Eigen3::Eigen)
if(CMAKE_CXX_COMPILER_ID MATCHES "Clang|GNU")
  target_compile_options(roi_framework_headers PRIVATE -Wall -Wextra -Werror -pedantic)
endif()
add_test(NAME roi_framework_headers_compile
  COMMAND "${CMAKE_COMMAND}" --build "${CMAKE_BINARY_DIR}" --target roi_framework_headers)
# 真实实现验收：只注册已有真实测试的模块（不再用 SKIP 冒充）。
add_subdirectory(implementation)

# Acceptance IDs execute real implementation tests.
add_test(NAME g0_named_state_rotation_symmetry COMMAND m06_aimer_rotation_policy)
add_test(NAME g3_aimer_copy_no_tracker_mutation COMMAND m06_aimer_copy)
add_test(NAME g3_control_frame_age_binding COMMAND m06_control_age)
add_test(NAME g4_uncertainty_floor_and_missing_errors COMMAND m08_uncertainty_floor_and_missing_errors)
add_test(NAME g4_uncertainty_jacobian_reference COMMAND m08_uncertainty_jacobian_reference)
add_test(NAME g4_resolution_tensor_decoder_shapes COMMAND m09_resolution_tensor_decoder)
add_test(NAME g4_resolution_joint_pixels_hysteresis COMMAND m09_resolution_joint_pixels)
add_test(NAME g4_async_frame_asset_binding COMMAND m09_async_frame_asset_binding)
add_test(NAME g4_localizer_asset_and_budget_gate COMMAND m09_localizer_asset_and_budget_gate)
add_test(NAME g4_noise_legacy_and_calibration_gate COMMAND m10_quality_legacy_noise)
add_test(NAME g3_bounded_sample_collection COMMAND m07_sample_budget)
add_test(NAME g3_sample_buffer_budget COMMAND dec04_regressions sample_clip)
add_test(NAME g4_replay_isolation_and_metric_scope COMMAND dec04_regressions replay_runtime)
add_test(NAME g4_session_split_and_manifest COMMAND m07_session_split)
add_test(NAME g4_resolution_missing_assets_disabled COMMAND m09_resolution_tensor_decoder)
add_test(NAME g3_display_content_not_geometry COMMAND m06_display_content)
add_test(NAME g3_periodic_search_single_inference COMMAND m06_scheduler_plan)
add_test(NAME g3_miss_switch_stale_reacquire COMMAND m06_scheduler_plan)
add_test(NAME g3_invalid_roi_fallback COMMAND m06_roi_bounds)
add_test(NAME g3_support_region_feature_independence COMMAND m06_roi_bounds)
add_test(NAME g3_unknown_geometry_full_search COMMAND m06_roi_bounds)
add_test(NAME g3_known_gimbal_rotation COMMAND m06_gimbal_rotation)
add_test(NAME g3_snapshot_query_no_mutation COMMAND m06_snapshot_query)
add_test(NAME g1_skipped_frame_feedback COMMAND m06_skipped_feedback)
add_test(NAME g0_model_candidate_bounds COMMAND m01_model_enumeration)
add_test(NAME g0_initialization_snapshot_value COMMAND m01_snapshot)
add_test(NAME g0_shared_propagation_equivalence COMMAND m01_propagation)
add_test(NAME g0_pnp_failure_and_ambiguity COMMAND m04_pnp_ambiguity)
add_test(NAME g0_pnp_image_evidence_only COMMAND m04_evidence_only)
add_test(NAME g0_geometry_definition_binding COMMAND m04_geometry_binding)
add_test(NAME g3_refinement_evidence_identity COMMAND m03_evidence_identity)
add_test(NAME g3_transform_roundtrip COMMAND m03_transform_roundtrip)
add_test(NAME g3_refinement_feature_compatibility COMMAND m03_refinement_compatibility)
add_test(NAME g1_imu_history_bounded_query COMMAND m02_pose_history)
add_test(NAME g1_latest_frame_delivery COMMAND dec04_regressions capture_adapter)
add_test(NAME g1_time_mapping_signs COMMAND m02_time_mapping)
add_test(NAME g1_eligibility_epoch_and_age COMMAND m02_eligibility)
add_test(NAME g0_initialization_model_provenance COMMAND m05_initialization_provenance)
add_test(NAME g2_initialization_single_consumption COMMAND m05_track_frame_transaction)
add_test(NAME g2_unknown_candidate_isolation COMMAND m05_track_frame_transaction)
add_test(NAME g2_one_to_one_association COMMAND m05_association_one_to_one)
add_test(NAME g2_same_class_two_vehicles COMMAND m05_association_one_to_one)
add_test(NAME g2_class_geometry_compatibility COMMAND m05_association_one_to_one)
add_test(NAME g0_prior_innovation_statistics COMMAND m05_innovation_gating)
add_test(NAME g2_rejection_does_not_refresh_age COMMAND m05_rejection_no_refresh)
add_test(NAME g2_geometry_revision_invalidates_prior COMMAND m05_rejection_no_refresh)
add_test(NAME g3_frame_processor_single_path COMMAND g4_runtime_pipeline_integration)
add_test(NAME g2_duplicate_commit_rejected COMMAND m01_transaction)
add_test(NAME g2_stale_transaction_rejected COMMAND m01_transaction)
add_test(NAME g2_atomic_commit_single_prediction COMMAND m05_track_frame_transaction)
add_test(NAME g0_geometry_unknown_detection_only COMMAND m05_track_frame_transaction)
add_test(NAME g3_missing_support_pnp_continues COMMAND m05_track_frame_transaction)
set_tests_properties(
  g0_named_state_rotation_symmetry
  g3_aimer_copy_no_tracker_mutation
  g3_control_frame_age_binding
  g4_uncertainty_floor_and_missing_errors
  g4_uncertainty_jacobian_reference
  g4_resolution_tensor_decoder_shapes
  g4_resolution_joint_pixels_hysteresis
  g4_async_frame_asset_binding
  g4_localizer_asset_and_budget_gate
  g4_noise_legacy_and_calibration_gate
  g3_bounded_sample_collection
  g3_sample_buffer_budget
  g4_replay_isolation_and_metric_scope
  g4_session_split_and_manifest
  g4_resolution_missing_assets_disabled
  g3_display_content_not_geometry
  g3_periodic_search_single_inference
  g3_miss_switch_stale_reacquire
  g3_invalid_roi_fallback
  g3_support_region_feature_independence
  g3_unknown_geometry_full_search
  g3_known_gimbal_rotation
  g3_snapshot_query_no_mutation
  g1_skipped_frame_feedback
  g0_model_candidate_bounds
  g0_initialization_snapshot_value
  g0_shared_propagation_equivalence
  g0_pnp_failure_and_ambiguity
  g0_pnp_image_evidence_only
  g0_geometry_definition_binding
  g3_refinement_evidence_identity
  g3_transform_roundtrip
  g3_refinement_feature_compatibility
  g1_imu_history_bounded_query
  g1_latest_frame_delivery
  g1_time_mapping_signs
  g1_eligibility_epoch_and_age
  g0_initialization_model_provenance
  g2_initialization_single_consumption
  g2_unknown_candidate_isolation
  g2_one_to_one_association
  g2_same_class_two_vehicles
  g2_class_geometry_compatibility
  g0_prior_innovation_statistics
  g2_rejection_does_not_refresh_age
  g2_geometry_revision_invalidates_prior
  g3_frame_processor_single_path
  g2_duplicate_commit_rejected
  g2_stale_transaction_rejected
  g2_atomic_commit_single_prediction
  g0_geometry_unknown_detection_only
  g3_missing_support_pnp_continues
  PROPERTIES LABELS "behavior;completed")
set_tests_properties(g4_replay_isolation_and_metric_scope PROPERTIES WORKING_DIRECTORY "${ROI_REPOSITORY_ROOT}")
set_tests_properties(roi_framework_headers_compile PROPERTIES LABELS "framework;compile_only")
include("${CMAKE_CURRENT_SOURCE_DIR}/pending_cases.cmake")
foreach(case IN LISTS ROI_PENDING_CASES)
  string(SUBSTRING "${case}" 0 2 stage)
  add_test(NAME "roi_behavior_${case}"
    COMMAND "${CMAKE_COMMAND}" -E echo "SKIP: ${case}: review contract only; no algorithm body.")
  set_tests_properties("roi_behavior_${case}" PROPERTIES
    SKIP_REGULAR_EXPRESSION "SKIP:" LABELS "behavior;pending_implementation;${stage}")
endforeach()
