# 验证记录：V4 当前结果与 V3/V2 历史

## V4 当前检查（2026-12-01，Asia/Shanghai）

本轮只有声明、类型和审阅文档；真实命令和限制见
[V4修改记录](CHANGES_2026-12-01_V4_FRAMEWORK.md#验收规格与真实执行结果)。
29个独立接口头文件及1个契约翻译单元编译通过，开启-Wall/-Wextra/-Werror/-pedantic。
真实依赖下8个生产头文件目标构建通过，保留既有YOLOBase缺虚析构警告。
CTest为 **1项接口编译通过、53项行为Skipped**；全部算法行为规格未实现。
53个ID在声明/注册/验收矩阵及实际CTest注册一致，25个本地文档链接及锚点有效。
审阅YAML语法和默认禁用/空几何检查通过；git diff --check通过。
28个框架头文件未发现函数体模式；SHA256核对121个受保护源码/模型/原配置/依赖文件无变化。
本次相对修改前更新25个文件、新增13个文件；局部审阅差异和检查清单保存在build/review-v4/。
未运行点阵屏/ROI/跟踪行为、录像、目标硬件、实车或训练，不报告精度/延迟/命中率收益。

## V3 历史检查（2026-12-01，Asia/Shanghai）

本轮只改函数框架和文档；详细命令、结果与限制见
[V3 调整记录](CHANGES_2026-12-01_V3_DOT_MATRIX.md#测试条件与本机实际结果)。
18个独立接口头文件与契约翻译单元编译通过；CTest为 **1项接口检查通过、32项行为Skipped**。
真实依赖下8个生产头文件目标构建通过，保留此前已记录的YOLOBase虚析构警告。
算法行为、点阵屏适配、完整工程及实车均未因此验证。无新增算法函数体。
32个行为ID在声明/注册/矩阵一致；14个本地文档链接存在；git diff --check通过。
修改前后SHA256核对121个受保护源码/模型/原配置/依赖文件无变化。

## V2 历史检查（以下保留原记录）

后续已安装本机通用依赖并通过真实库/API检查，详见
[依赖安装记录](../../dev/dependencies/README.md)。以下保留V2框架审阅时的历史结果；
其中“未编译生产头文件/缺OpenCV”已由后续记录更新；24组是V2当时的行为规格数，V3为32组，均未实现。

日期：2026-12-01（Asia/Shanghai）。阶段：函数框架审阅，算法体刻意不填。

## 仓库与改动保护

- 独立克隆公开main的基线仍为 bd9f5e798fa3c6dd3b483ae6627796afb41c608d。
- 本地分支 codex/predictive-roi-framework；本轮没有提交、推送、重置或切换基线。
- 修改前保存了本地SHA256清单；核对100个受保护源码/原配置/根CMake/用户文件，无变化。
- 原 .cpp（不含新增检查设施的契约翻译单元）、原标定、入口均未改。
- 新增的是数据结构、函数声明、注释、样例、文档和编译/待实现测试注册设施。
- .DS_Store原样保留，不把它算作本轮改动。

## 接口编译检查

本机：macOS arm64，Apple Clang 21.0.0，CMake 4.4.4，C++17。

实际执行：

```bash
cmake -S tests/predictive_roi -B build/roi-framework
cmake --build build/roi-framework --target roi_framework_headers --parallel 2
ctest --test-dir build/roi-framework --output-on-failure
```

结果：配置和构建退出码0。17个独立标准库接口头文件各自编译，另编译契约翻译单元。
编译选项为 -Wall -Wextra -Werror -pedantic。

CTest共25项：**1项接口编译检查通过，24项行为测试Skipped**。
G0待实现6项、G1待实现4项、G2待实现5项、G3待实现9项。
不能把CTest的100%汇总解释为25项算法验证通过。

编译检查覆盖值快照/const边界、网络/原图坐标类型和真实观测输入接口。
不链接或调用任何新预测/关联/检测函数，也不编译依赖Eigen/OpenCV/OpenVINO的生产适配头文件。
因此不能据此声明越界、NIS、PnP、关联、时间或ROI行为已修复。

## 原工程构建检查

本轮实际再次执行：

```bash
cmake -S . -B build/baseline-probe
```

退出码1，根CMakeLists.txt:9的find_package(OpenCV REQUIRED)失败，缺少可用OpenCVConfig.cmake。
没有进入生产代码编译。Eigen/OpenVINO/相机SDK/SocketCAN/ROS2等后续依赖仍待实际核实。
没有安装新依赖、伪造头文件或切换后端来掩盖失败。

## 文档与框架一致性检查

- 24个测试声明、24个CTest注册名、TEST_PLAN的24个验收ID集合一致。
- 审阅文档本地链接检查无断链。
- 新框架头文件未发现函数体模式；所有算法仍仅声明。
- git diff --check通过；原源码/原配置保护检查通过。

## 尚未执行

G0–G3全部行为测试、生产头文件/完整工程构建、OpenVINO真模型推理、U/C/R录像对照、
设备曝光/IMU采样时间测量、独立标签的角点/位姿/准确率评估、目标硬件P95/P99和实车验证。

没有新的训练资产、概率覆盖保证、精度/延迟或命中率提升结论。
具体变化与仍待审阅的取舍见CHANGES_2026-12-01_V2.md。
