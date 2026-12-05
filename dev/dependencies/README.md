# 本机依赖安装记录：macOS ARM64

日期：2026-12-01（Asia/Shanghai）。主机：macOS arm64，Apple Clang 21.0.0。
本次为工程开发安装通用依赖，未填写预测 ROI 算法体、修改原模型或移植整车硬件代码。

## 安装方式和范围

依赖安装在项目 `.deps/env/`，micromamba 位于 `.deps/bin/micromamba`。
未安装系统 Homebrew，未修改全局 Shell 启动文件；通过 run.py 仅给当前子进程设置路径。
`.deps/` 已加入项目 .gitignore，环境和下载内容不提交 Git。

micromamba 本次版本2.10.0，bootstrap压缩包SHA256：
`acef4eaab19ec2174ad5a449e5aad981ca326270db819502ff096a92fc31caa6`。
C++库使用conda-forge的osx-arm64/noarch构建；不是Ubuntu NUC部署环境的二进制副本。

## 实际安装版本

| 依赖 | 版本 |
| --- | --- |
| OpenVINO运行库、C++开发包、ARM CPU与IR/ONNX前端 | 2024.6.0 |
| OpenCV | 4.10.0 |
| Eigen | 3.4.0 |
| fmt | 10.2.1 |
| spdlog | 1.14.1 |
| yaml-cpp | 0.8.0 |
| nlohmann_json | 3.12.0 |
| libusb | 1.0.30 |
| Ceres | 2.2.0 |
| TBB / tbb-devel | 2021.13.0 |
| CMake | 3.31.8 |
| Ninja | 1.13.2 |
| pkg-config | 0.29.2 |

含SuiteSparse、glog/gflags、OpenMP、视频编解码等传递依赖，共143个已安装包。
实际关键包信息见 [installed-macos-arm64.json](installed-macos-arm64.json)。
全部143包的精确下载URL及校验值见 [macos-arm64.explicit.txt](macos-arm64.explicit.txt)。
[environment-macos-arm64.yml](environment-macos-arm64.yml)用于表达兼容版本范围；重建优先使用精确锁。

OpenVINO的C++开发文件在单独的libopenvino-dev包中；只装运行库不足以find_package。
开发包约束TBB2021.13，已统一运行/开发版本，不能随意只更新TBB。
实际OpenVINO CMake配置位于 `.deps/env/lib/cmake/openvino2024.6.0/`。

OpenCV包的build字符串含headless，但实际 `cv::getBuildInformation()` 报告GUI为COCOA；
本轮未打开真实调试窗口。没有安装不匹配的Qt6变体或另换一套OpenCV大版本。

## 使用和重建

在仓库根目录执行，普通macOS终端无需激活全局环境：

```bash
# 在新副本重建同版本环境；当前机器已安装，无需再次执行
python3 dev/dependencies/install_macos.py

# 显式使用本项目依赖，不影响其他项目
python3 dev/dependencies/run.py cmake --version
python3 dev/dependencies/run.py cmake -S dev/dependencies/probe -B build/dependency-probe -G Ninja
python3 dev/dependencies/run.py cmake --build build/dependency-probe --parallel 2
python3 dev/dependencies/run.py ctest --test-dir build/dependency-probe --output-on-failure
```

run.py为当前子进程配置PATH、CMAKE_PREFIX_PATH、PKG_CONFIG_PATH；不设置伪造平台或系统头。
锁文件仅适用于Apple Silicon macOS；不能给Ubuntu或Intel Mac直接使用。

## 真实构建与运行结果

独立依赖检查CMake配置/构建退出码0。Ceres的SuiteSparse配置需要启用C和CXX语言，
检查目标已正确启用，并找到真实OpenMP C运行库。

以下8个生产头文件使用真实Eigen/OpenCV/OpenVINO编译通过，不再只是标准库前向声明：

- armor.hpp、solver.hpp、target.hpp、tracker.hpp；
- yolo.hpp、yolos/yolov5.hpp、yolos/yolo11.hpp、roi/detection_frame.hpp。

原YOLOBase缺少虚析构函数触发了编译警告，未在依赖安装任务中擅自修改。
编译通过不代表新声明已有定义或可链接调用。

4项依赖运行检查全部通过：

| 检查 | 真实执行范围与结果 |
| --- | --- |
| dependency_libraries | Eigen数值解、OpenCV理想PnP/重投影、YAML解析、Ceres空问题求解、libusb版本查询、OpenVINO CPU枚举通过 |
| dependency_openvino_ir_cpu | 仓库yolov5.xml在CPU编译并用零输入推理；输出[1,25200,22]，非空且有限 |
| dependency_openvino_yolo11_cpu | 仓库yolo11.xml在CPU编译并用零输入推理；输出[1,50,8400]，非空且有限 |
| dependency_openvino_onnx_cpu | tiny_resnet.onnx在CPU编译并用batch=1零输入推理；输出[1,9]，非空且有限 |

模型文件没有修改。动态batch的分类输入由诊断程序明确指定1，与原分类器实际输入形状一致。
这些是依赖/API检查，不能当作目标检出、角点误差、ROI、跟踪或实车验证。
原框架24组行为测试仍未实现，不因为这里4项通过就改变状态。

本轮受限执行环境中OpenVINO模型编译曾报 `bad err=11 in Xbyak::Error`；
在获准的本机执行环境重跑后，上述4项均通过。后续在Codex执行需要相应的本机JIT执行能力，
不要通过修改模型或假后端掩盖这个执行环境差异。

## 原整车工程仍存在的平台边界

本轮执行：

```bash
python3 dev/dependencies/run.py cmake -S . -B build/macos-native-probe
```

OpenCV、fmt、Eigen、spdlog、yaml-cpp、JSON、OpenVINO均已可发现；配置随后在
[io/CMakeLists.txt](../../io/CMakeLists.txt)的架构判断停止：`Unsupported architecture: arm64!`。

这不只是增加一个arm64条件可以解决：

- [SocketCAN](../../io/socketcan.hpp)直接包含linux/can.h和sys/epoll.h，属于Linux接口。
- 仓库海康/迈德威视arm64 .so经file检查为GNU/Linux ELF，不能在macOS原生链接加载。
- 本轮未安装或验证可替代它们的macOS厂商SDK，也未改相机/通信适配层。
- sentry还依赖ROS2及sp_msgs；本机未提供，不冒充完成整车依赖安装。
- 原配置device=GPU面向部署设备；本机实际验证设备为CPU，没有验证Intel GPU推理。

完整整车构建应在真实目标Linux环境继续配置厂商SDK、CAN和相应ROS2/sp_msgs。
本机现在具备可用的通用C++开发与CPU模型验证环境，原工程完整运行仍未达成。

## 本次文件变动

新增本目录的环境说明、精确锁、关键版本记录、安装/执行脚本和probe。
项目.gitignore只增加.deps/，原算法.cpp、模型、标定和根CMake均保留。
未安装VM/容器/系统驱动，未改系统安全设置，未提交或推送。

## 来源

- [micromamba官方安装说明](https://mamba.readthedocs.io/en/stable/installation/micromamba-installation.html)
- [OpenVINO 2024 macOS ARM64官方安装说明](https://docs.openvino.ai/2024/get-started/install-openvino/install-openvino-archive-macos.html)
- [conda-forge OpenVINO 2024.6包](https://anaconda.org/conda-forge/openvino/files/manage?version=2024.6.0)
- [conda-forge OpenCV](https://anaconda.org/channels/conda-forge/packages/libopencv)
- [conda-forge Ceres](https://anaconda.org/channels/conda-forge/packages/ceres-solver)
