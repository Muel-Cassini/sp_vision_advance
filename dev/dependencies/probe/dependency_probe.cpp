// 依赖安装诊断：使用已安装库的真实 API；不实现或调用预测 ROI 算法。
#include <Eigen/Dense>
#include <ceres/ceres.h>
#include <ceres/version.h>
#include <fmt/format.h>
#include <libusb.h>
#include <nlohmann/json.hpp>
#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>
#include <openvino/openvino.hpp>
#include <spdlog/spdlog.h>
#include <spdlog/version.h>
#include <yaml-cpp/yaml.h>

#include <cmath>
#include <cstring>
#include <iostream>
#include <stdexcept>
#include <vector>

int main(int argc, char ** argv)
{
  try {
    Eigen::Matrix2d matrix;
    matrix << 4, 1, 1, 3;
    const Eigen::Vector2d rhs(1, 2);
    const Eigen::Vector2d solution = matrix.ldlt().solve(rhs);
    if ((matrix * solution - rhs).norm() > 1e-12)
      throw std::runtime_error("Eigen numeric dependency probe failed");

    const std::vector<cv::Point3f> object_points{
      {-0.1f, -0.05f, 0}, {0.1f, -0.05f, 0}, {0.1f, 0.05f, 0}, {-0.1f, 0.05f, 0}};
    const cv::Mat camera = (cv::Mat_<double>(3, 3) << 500, 0, 320, 0, 500, 240, 0, 0, 1);
    const cv::Vec3d true_rotation(0.1, 0.2, 0), true_translation(0, 0, 2);
    std::vector<cv::Point2f> pixels, reprojection;
    cv::projectPoints(object_points, true_rotation, true_translation, camera, cv::Mat(), pixels);
    cv::Vec3d rotation, translation;
    if (!cv::solvePnP(object_points, pixels, camera, cv::Mat(), rotation, translation,
                      false, cv::SOLVEPNP_IPPE))
      throw std::runtime_error("OpenCV solvePnP dependency probe failed");
    cv::projectPoints(object_points, rotation, translation, camera, cv::Mat(), reprojection);
    if (cv::norm(pixels, reprojection, cv::NORM_INF) > 1e-3)
      throw std::runtime_error("OpenCV reprojection dependency probe failed");

    const auto yaml = YAML::Load("dependency_probe: true");
    if (!yaml["dependency_probe"].as<bool>())
      throw std::runtime_error("yaml-cpp dependency probe failed");

    ceres::Problem problem;
    ceres::Solver::Options options;
    ceres::Solver::Summary summary;
    options.minimizer_progress_to_stdout = false;
    ceres::Solve(options, &problem, &summary);
    if (!summary.IsSolutionUsable())
      throw std::runtime_error("Ceres dependency probe failed");

    ov::Core core;
    const auto usb = libusb_get_version();
    nlohmann::json report{
      {"opencv", CV_VERSION},
      {"eigen", fmt::format("{}.{}.{}", EIGEN_WORLD_VERSION, EIGEN_MAJOR_VERSION, EIGEN_MINOR_VERSION)},
      {"fmt", FMT_VERSION}, {"spdlog", fmt::format("{}.{}.{}", SPDLOG_VER_MAJOR, SPDLOG_VER_MINOR, SPDLOG_VER_PATCH)},
      {"ceres", CERES_VERSION_STRING}, {"openvino", ov::get_openvino_version().description},
      {"openvino_build", ov::get_openvino_version().buildNumber},
      {"devices", core.get_available_devices()},
      {"libusb", fmt::format("{}.{}.{}", usb->major, usb->minor, usb->micro)}};
    const auto & build_info = cv::getBuildInformation();
    const auto gui_position = build_info.find("GUI:");
    if (gui_position != std::string::npos)
      report["opencv_gui"] = build_info.substr(
        gui_position, build_info.find('\n', gui_position) - gui_position);

    if (argc > 1) {
      const auto model = core.read_model(argv[1]);
      auto compiled = core.compile_model(model, "CPU");
      auto request = compiled.create_infer_request();
      for (std::size_t index = 0; index < compiled.inputs().size(); ++index) {
        const auto port = compiled.input(index);
        const auto partial_shape = port.get_partial_shape();
        if (partial_shape.rank().is_dynamic())
          throw std::runtime_error("Dependency probe requires a known input rank");
        ov::Shape shape;
        for (std::size_t axis = 0; axis < static_cast<std::size_t>(partial_shape.rank().get_length()); ++axis) {
          if (partial_shape[axis].is_static()) shape.push_back(partial_shape[axis].get_length());
          else if (axis == 0) shape.push_back(1);  // 当前分类模型的动态 batch 显式取1。
          else throw std::runtime_error("Unknown dynamic non-batch input dimension");
        }
        ov::Tensor input(port.get_element_type(), shape);
        std::memset(input.data(), 0, input.get_byte_size());
        request.set_input_tensor(index, input);
      }
      request.infer();
      nlohmann::json outputs = nlohmann::json::array();
      for (std::size_t index = 0; index < compiled.outputs().size(); ++index) {
        const auto output = request.get_output_tensor(index);
        if (output.get_size() == 0) throw std::runtime_error("Empty OpenVINO output");
        if (output.get_element_type() == ov::element::f32) {
          for (std::size_t item = 0; item < output.get_size(); ++item)
            if (!std::isfinite(output.data<const float>()[item]))
              throw std::runtime_error("Non-finite OpenVINO output");
        }
        outputs.push_back(output.get_shape());
      }
      report["model"] = argv[1];
      report["device"] = "CPU";
      report["output_shapes"] = outputs;
      report["input"] = "synthetic zeros; dependency validation only";
    }
    spdlog::info("Dependency APIs and dynamic libraries are usable");
    std::cout << report.dump(2) << '\n';
    return 0;
  } catch (const std::exception & error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
