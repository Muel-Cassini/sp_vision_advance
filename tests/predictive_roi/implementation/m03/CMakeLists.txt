cmake_minimum_required(VERSION 3.16)
project(predictive_roi_m03 LANGUAGES CXX)

enable_testing()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(Eigen3 QUIET)
find_package(OpenCV QUIET)
find_package(fmt QUIET)
find_package(spdlog QUIET)

if(NOT Eigen3_FOUND OR NOT OpenCV_FOUND)
  message(WARNING
    "M03 tests need real Eigen3 and OpenCV; nothing will be built. "
    "Do not substitute fake headers to make this configuration appear to succeed.")
  return()
endif()

if(NOT fmt_FOUND OR NOT spdlog_FOUND)
  message(WARNING
    "M03 tests need real fmt and spdlog (used by tools/logger.hpp); nothing will be built. "
    "Do not substitute fake headers to make this configuration appear to succeed.")
  return()
endif()

set(M03_REPOSITORY_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../../..")
get_filename_component(M03_REPOSITORY_ROOT "${M03_REPOSITORY_ROOT}" ABSOLUTE)

# 被测的真实模块实现。全部是 M03 权限内的源文件。
set(M03_SOURCES
  "${M03_REPOSITORY_ROOT}/tasks/auto_aim/roi/transform.cpp"
  "${M03_REPOSITORY_ROOT}/tasks/auto_aim/roi/network.cpp"
  "${M03_REPOSITORY_ROOT}/tasks/auto_aim/armor.cpp"
)

find_package(Threads REQUIRED)

function(m03_add_test name)
  add_executable(${name} ${name}.cpp ${M03_SOURCES})
  target_include_directories(${name} PRIVATE "${M03_REPOSITORY_ROOT}")
  target_link_libraries(${name} PRIVATE
    Eigen3::Eigen
    ${OpenCV_LIBS}
    fmt::fmt
    spdlog::spdlog
    Threads::Threads
  )
  target_compile_options(${name} PRIVATE -Wall -Wextra)
  target_compile_definitions(${name} PRIVATE M03_REPOSITORY_ROOT="${M03_REPOSITORY_ROOT}")
  add_test(NAME ${name} COMMAND ${name})
  set_tests_properties(${name} PROPERTIES LABELS "m03;p1_core")
endfunction()

# g3_transform_roundtrip：坐标往返、非零原点、奇数尺寸、四侧 padding、空结果。
m03_add_test(m03_transform_roundtrip)

# g3_refinement_feature_compatibility：detector_only/legacy_lightbar 的能力门控。
m03_add_test(m03_refinement_compatibility)

# g3_refinement_evidence_identity：证据/ID/角点在过滤重排后仍按 ID 连接。
# 纯离线：只验证证据容器与 ID 传播，不链接 YOLO（那需要真实 OpenVINO 模型）。
m03_add_test(m03_evidence_identity)

# 解码布局：两个分支各自的真实列/行定义与点序。
m03_add_test(m03_decode_layout)
