cmake_minimum_required(VERSION 3.16)
project(sp_vision_dependency_probe LANGUAGES C CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
enable_testing()

find_package(OpenCV 4 REQUIRED COMPONENTS core imgproc calib3d imgcodecs videoio dnn)
find_package(Eigen3 3.4 REQUIRED NO_MODULE)
find_package(fmt REQUIRED)
find_package(spdlog REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(OpenVINO 2024.6 REQUIRED COMPONENTS Runtime)
find_package(Ceres REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(USB REQUIRED IMPORTED_TARGET libusb-1.0)

if(TARGET yaml-cpp::yaml-cpp)
  set(PROBE_YAML_TARGET yaml-cpp::yaml-cpp)
else()
  set(PROBE_YAML_TARGET yaml-cpp)
endif()

get_filename_component(SP_VISION_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../.." ABSOLUTE)
add_executable(sp_dependency_probe dependency_probe.cpp)
target_include_directories(sp_dependency_probe PRIVATE ${OpenCV_INCLUDE_DIRS})
target_link_libraries(sp_dependency_probe PRIVATE
  ${OpenCV_LIBS} Eigen3::Eigen fmt::fmt spdlog::spdlog ${PROBE_YAML_TARGET}
  nlohmann_json::nlohmann_json openvino::runtime Ceres::ceres PkgConfig::USB)

# 编译真实生产头文件，不构造/调用尚无定义的新框架方法。
# Aimer/CBoard 引入 Linux SocketCAN，留给真实 Linux 构建；不伪造系统头。
set(PRODUCTION_HEADERS
  tasks/auto_aim/armor.hpp
  tasks/auto_aim/solver.hpp
  tasks/auto_aim/target.hpp
  tasks/auto_aim/tracker.hpp
  tasks/auto_aim/yolo.hpp
  tasks/auto_aim/yolos/yolov5.hpp
  tasks/auto_aim/yolos/yolo11.hpp
  tasks/auto_aim/roi/detection_frame.hpp)
set(PRODUCTION_HEADER_SOURCES)
foreach(header IN LISTS PRODUCTION_HEADERS)
  string(REPLACE "/" "_" token "${header}")
  set(source "${CMAKE_CURRENT_BINARY_DIR}/${token}.cpp")
  file(GENERATE OUTPUT "${source}" CONTENT "#include \"${header}\"\n")
  list(APPEND PRODUCTION_HEADER_SOURCES "${source}")
endforeach()
add_library(sp_production_headers OBJECT ${PRODUCTION_HEADER_SOURCES})
target_include_directories(sp_production_headers PRIVATE "${SP_VISION_ROOT}" ${OpenCV_INCLUDE_DIRS})
target_link_libraries(sp_production_headers PRIVATE
  Eigen3::Eigen openvino::runtime fmt::fmt spdlog::spdlog ${PROBE_YAML_TARGET}
  nlohmann_json::nlohmann_json)

add_test(NAME dependency_libraries COMMAND sp_dependency_probe)
set_tests_properties(dependency_libraries PROPERTIES TIMEOUT 120)
add_test(NAME dependency_openvino_ir_cpu
  COMMAND sp_dependency_probe "${SP_VISION_ROOT}/assets/yolov5.xml")
add_test(NAME dependency_openvino_yolo11_cpu
  COMMAND sp_dependency_probe "${SP_VISION_ROOT}/assets/yolo11.xml")
add_test(NAME dependency_openvino_onnx_cpu
  COMMAND sp_dependency_probe "${SP_VISION_ROOT}/assets/tiny_resnet.onnx")
set_tests_properties(dependency_openvino_ir_cpu dependency_openvino_yolo11_cpu dependency_openvino_onnx_cpu
  PROPERTIES TIMEOUT 180)
