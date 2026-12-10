cmake_minimum_required(VERSION 3.16)

set(OpenVINO_DIR "/opt/intel/openvino_2024.6.0/runtime/cmake")

find_package(OpenVINO REQUIRED COMPONENTS Runtime)

add_subdirectory(planner/tinympc)

add_library(auto_aim OBJECT 
    armor.cpp
    classifier.cpp 
    detector.cpp
    solver.cpp
    aimer.cpp
    target.cpp
    tracker.cpp
    voter.cpp
    shooter.cpp
    yolo.cpp
    yolos/yolov5.cpp
    yolos/yolov8.cpp
    yolos/yolo11.cpp
    multithread/commandgener.cpp
    multithread/mt_detector.cpp
    multithread/async_detector.cpp
    planner/planner.cpp
    # [predictive ROI] 配置、核心时序/几何、观测层与 ROI/运行时编排。
    # 新增源文件必须显式列入，否则不会被编译（此前的 M00 列表只含两个配置源）。
    core/geometry.cpp
    core/estimate.cpp
    core/transaction.cpp
    core/time_alignment.cpp
    observation/association.cpp
    observation/geometry_resolver.cpp
    observation/initialization.cpp
    observation/quality.cpp
    observation/localizer.cpp
    roi/config.cpp
    roi/predictor.cpp
    roi/snapshot.cpp
    roi/scheduler.cpp
    roi/transform.cpp
    roi/network.cpp
    roi/uncertainty.cpp
    roi/resolution.cpp
    roi/async_binding.cpp
    roi/pipeline.cpp
    roi/debug.cpp
    # [predictive ROI / M07] 场次划分、回放报告；与 debug.cpp 同属 M07。
    data/session.cpp
    evaluation/replay.cpp
    evaluation/replay_runtime.cpp
    runtime/configuration.cpp
    runtime/control.cpp
    runtime/frame_processor.cpp
    ../omniperception/decider_core.cpp
    target_transactions.cpp
)

target_link_libraries(auto_aim io openvino::runtime tinympcstatic)