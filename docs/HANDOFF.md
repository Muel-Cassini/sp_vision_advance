# 队员接手指南

当前可接手的是已经实现并完成本机软件复核的同步 C/R 主链，以及 U 路径的异步检测（`AsyncDetector`，独立 YOLO 线程 + 有界队列）。不是需要从声明补全的空框架。新点阵屏实物/模型和实车验证仍未完成。

## 推荐接手顺序

旧装甲与 Steam 格式塔首轮接手优先阅读 [部署方案](deployment/ROUND1_LEGACY_GESTALT.md)、[验收矩阵](deployment/ROUND1_ACCEPTANCE.md) 和 [另一台电脑交接](deployment/ROUND1_HANDOFF.md)。本轮已记录方案，尚无仿真可执行入口；C/R 异步可以用旧板兼容资产推进，不必等待新屏。

1. 读根 README、ARCHITECTURE.md 和验证记录，确认完成范围。
2. 安装对应平台依赖，恢复冻结夹具，完成离线 CTest。优先看 round7_regressions 的真实模型/Tracker 正反例。
3. 确认自己的任务是检测、时序、几何、状态、ROI、控制还是数据；先读表中的生产入口和对应测试。
4. 需要实车时先补齐设备、模型、标定、时间映射和物理几何，再构建 Linux 整车；不要将测试参数作为实车参数。

## 模块地图

| 领域 | 实际文件/目录 | 关键职责 |
| --- | --- | --- |
| 同步总入口 | src/sentry.cpp；tasks/auto_aim/runtime/frame_processor.cpp | 采集与姿态绑定、唯一检测/跟踪编排、输出前控制复核 |
| 采集与时序 | io/frame_delivery.*、io/pose_history.*、core/time_alignment.* | 最新帧所有权、有限 IMU 包围查询、时间与资格 |
| 检测与坐标 | yolo.*、yolos/yolov5.*、yolos/yolo11.*、roi/network.*、roi/transform.* | 实际推理、分支输出解释、唯一原图恢复 |
| 几何与 PnP | core/geometry.*、solver.*、observation/geometry_resolver.* | 物点/类别/点义资产、IPPE、多解/深度/重投影检查 |
| 关联与状态 | observation/association.*、initialization.*、tracker.*、target_transactions.cpp、core/estimate.* | 同先验关联、只读预测、消费记录与正式提交 |
| ROI 与回退 | roi/snapshot.*、predictor.*、scheduler.*、pipeline.* | 全车候选、包围/扩边、周期全图、单次预算 |
| Aimer / Shooter | aimer.*、shooter.*、runtime/control.* | 未来命中预测、实际 ShootMode、控制资格 |
| 条件扩展 | roi/uncertainty.*、resolution.*、observation/localizer.*、quality.* | 保守边界、预热档位、局部网络与校准 R |
| 数据和评估 | roi/debug.*、data/session.*、evaluation/replay* | 有界采样、场次划分、隔离 U/C/R 回放 |
| 回归 | tests/predictive_roi | 软件契约、合成闭环与真实入口编译 |

表中 core、observation、roi 和 runtime 均位于 tasks/auto_aim 下。多数算法实现同时被生产 CMake 与独立离线 CMake 编译。新增文件不能只加进测试。

## 当前优先入口

- 构建与测试：[BUILD_AND_TEST.md](BUILD_AND_TEST.md)
- 配置与运行：[RUNTIME.md](RUNTIME.md)
- 依赖关系：[ARCHITECTURE.md](ARCHITECTURE.md)
- 下一步验收：[NEXT_STEPS.md](NEXT_STEPS.md)
- 结果与边界：[validation/2026-12-05.md](validation/2026-12-05.md)

历史 M00–M10 提示词和所有权表继续供追溯，但其中“待实现”是当时任务状态。当前代码已集成，先依据生产源码和最新验证记录工作。没有预设人员分配，也没有在本次发布中邀请协作者；队员可以按自己模块开分支/PR，写权限由仓库维护者添加。
