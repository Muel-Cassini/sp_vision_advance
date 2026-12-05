cmake_minimum_required(VERSION 3.16)
project(predictive_roi_m08_tests LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

enable_testing()

find_package(Eigen3 3.4 REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core calib3d imgproc)
find_package(fmt REQUIRED)
find_package(spdlog REQUIRED)
find_package(yaml-cpp REQUIRED)

set(M08_REPOSITORY_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../../..")
get_filename_component(M08_REPOSITORY_ROOT "${M08_REPOSITORY_ROOT}" ABSOLUTE)

# M08 实现 + 它依赖的 ROI/核心/求解器真实代码。
set(M08_SOURCES
  ${M08_REPOSITORY_ROOT}/tasks/auto_aim/roi/uncertainty.cpp
  ${M08_REPOSITORY_ROOT}/tasks/auto_aim/roi/predictor.cpp
  ${M08_REPOSITORY_ROOT}/tasks/auto_aim/roi/snapshot.cpp
  ${M08_REPOSITORY_ROOT}/tasks/auto_aim/solver.cpp
  ${M08_REPOSITORY_ROOT}/tasks/auto_aim/observation/geometry_resolver.cpp
  ${M08_REPOSITORY_ROOT}/tasks/auto_aim/core/geometry.cpp
  ${M08_REPOSITORY_ROOT}/tasks/auto_aim/core/estimate.cpp
  ${M08_REPOSITORY_ROOT}/tasks/auto_aim/core/transaction.cpp
  ${M08_REPOSITORY_ROOT}/tasks/auto_aim/armor.cpp
  ${M08_REPOSITORY_ROOT}/tools/math_tools.cpp
  ${M08_REPOSITORY_ROOT}/tools/extended_kalman_filter.cpp
  ${M08_REPOSITORY_ROOT}/tools/logger.cpp
)

function(m08_add_test name)
  add_executable(${name} ${name}.cpp ${M08_SOURCES})
  target_include_directories(${name} PRIVATE
    ${M08_REPOSITORY_ROOT}
    ${M08_REPOSITORY_ROOT}/.deps/env/include
    ${M08_REPOSITORY_ROOT}/.deps/env/include/eigen3
    ${M08_REPOSITORY_ROOT}/.deps/env/include/opencv4
  )
  target_link_libraries(${name} PRIVATE
    Eigen3::Eigen
    opencv_core opencv_calib3d opencv_imgproc
    fmt::fmt spdlog::spdlog yaml-cpp::yaml-cpp
  )
  target_compile_definitions(${name} PRIVATE
    M08_REPOSITORY_ROOT="${M08_REPOSITORY_ROOT}")
  target_compile_options(${name} PRIVATE -Wall -Wextra)
  add_test(NAME ${name} COMMAND ${name})
  set_tests_properties(${name} PROPERTIES LABELS "m08;p4_conditional")
endfunction()

# g4_uncertainty_floor_and_missing_errors
m08_add_test(m08_uncertainty_floor_and_missing_errors)

# g4_uncertainty_jacobian_reference
m08_add_test(m08_uncertainty_jacobian_reference)
