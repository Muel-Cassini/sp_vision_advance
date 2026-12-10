# sp_vision_advance

基于 [TongjiSuperPower/sp_vision_25](https://github.com/TongjiSuperPower/sp_vision_25) 的改良自瞄算法：保留 PnP、整车 EKF、Aimer 和 Shooter 主链，接入按图像时刻预测的 ROI，并提供显式回退、观测关联、逐帧来源绑定和可复现的软件测试。

本仓库面向队员协作接手。实际改造基线为 `bd9f5e798fa3c6dd3b483ae6627796afb41c608d`；改良部分没有已验证的精度、命中率或实车提速结论。原项目的性能结果属于上游，见 [原始说明](README.upstream.md)。

## 先看这几份文档

| 任务 | 入口 |
| --- | --- |
| 第一天接手：当前完成度、入口与模块边界 | [队员接手指南](docs/HANDOFF.md) |
| 安装依赖、从干净副本构建与运行测试 | [构建与测试](docs/BUILD_AND_TEST.md) |
| 旧装甲、i7-13620H 与 Steam 格式塔首轮接入 | [完整部署方案](docs/deployment/ROUND1_LEGACY_GESTALT.md)、[跨电脑交接](docs/deployment/ROUND1_HANDOFF.md) |
| U/C/R 模式、配置条件、启动和回退 | [配置与运行](docs/RUNTIME.md) |
| 时间、几何、观测及一次提交的约束 | [实际链路与接口](docs/ARCHITECTURE.md) |
| 当前真实验证结果与未验证项 | [最新验证记录](docs/validation/2026-12-10.md)、[首发验证](docs/validation/2026-12-05.md) |
| 开分支、提交 PR、补充实验记录 | [协作约定](CONTRIBUTING.md) |
| 上游决策/控制层遗漏、异步推理定位与 V4 效果评估 | [分析记录](docs/analysis/2026-12-09_upstream_review_and_v4_assessment.md) |
| 上游还有哪些高价值模块没检查/没落地 | [未完全检查清单](docs/analysis/2026-12-09_upstream_backlog.md) |
| 本次改动、验证边界与异步性能结论 | [变更记录](docs/CHANGELOG.md) |
| 最高价值的下一步任务 | [后续验证入口](docs/NEXT_STEPS.md) |

## 本轮改了什么

- 修复 Armor 初始化、Aimer 角速度判定等原链问题，统一复用状态传播和原几何 R。
- 新增最新帧交付、IMU 历史查询、显式时间映射及图像/姿态/观测年龄资格。
- 增加受检 PnP、物点 ID 对应、IPPE 多解筛选、创新门控与一对一观测关联。
- 用只读状态快照预测至本帧图像时刻，按实际 2/3/4 板模型重投影，生成、扩展和裁切 ROI。
- 保存逐帧裁剪/实际整数缩放/补边变换，完整恢复原图坐标；失锁、过期、无效 ROI 和周期搜索走全图，每帧至多一次主检测。
- 接入唯一正式状态提交、本帧控制资格和发送前复核；预测角点不充当检测，漏检不刷新真实观测时刻。
- 提供默认关闭的 G4 扩展：保守不确定性边界、预热模型池与输入档位、局部定位、独立校准 R，以及有界困难样本采集。
- U 路径接入异步检测：采集线程只取帧，独立 YOLO 推理线程做 detect，主线程继续 Tracker/Aimer/Shooter；队列满丢旧帧，结果超过 `max_frame_age_ms` 丢弃。

## 快速验证

Apple Silicon macOS：

```bash
python3 dev/dependencies/install_macos.py
python3 dev/predictive_roi/prepare_frozen_baseline.py
python3 dev/dependencies/run.py cmake -S tests/predictive_roi -B build/roi -G Ninja
python3 dev/dependencies/run.py cmake --build build/roi --parallel 4
python3 dev/dependencies/run.py ctest --test-dir build/roi --output-on-failure -j 4
```

`prepare_frozen_baseline.py` 用发布的 55 KB 历史差异夹具与哈希匹配的仓库文件恢复 M00 冻结基线，无需获取开发者的 `build/`。依赖锁只适用于 macOS ARM64；Linux 的构建入口、依赖差异及整车限制见 [构建文档](docs/BUILD_AND_TEST.md)。

当前软件验收为 **132 项注册、131 Passed、1 Skipped、0 Failed**；唯一跳过项为完整 U/C 录制场次行为回归。独立新构建的 `round7_regressions` 为 **176 个断言、0 失败**。本次发布复核见 [最新验证页](docs/validation/2026-12-10.md)，根目录 CI 只检查交接资料和夹具完整性，不代表算法或硬件验收。

## 当前边界

- 2026-12-10 首轮计划固定旧装甲权重和 640 输入，比较预测 ROI、时间对齐与最新帧异步调度；格式塔桥、仿真入口和 C/R 异步执行器尚未实现。用户已确认 Steam 版，BuildID/接口/拓扑仍待核验，见部署方案与验收表。
- 主要接入 `src/sentry.cpp`；U 路径已增加 `AsyncDetector`（独立 YOLO 推理线程、有界队列、结果年龄门控），在 `configs/sentry.yaml` 的 `async_inference` 中默认开启，可关闭。C/R 路径仍同步；V4 的异步执行器尚未接入。
- `upstream_reference` 是 U 原参考路径；`corrected_baseline` 且 ROI 关闭是 C 修正后全图；同一 corrected 链开启 ROI 是 R。关闭 ROI 不会自动关闭时间、关联和提交修补。
- 新点阵屏结构、尺寸、关键点定义、安装几何和训练资产尚未确认。未知几何只检测/采样；合法 PnP 但缺 ROI 支撑时可全图跟踪。
- 现有示例标定、模型和配置用于兼容验证，不能当成本队机器或新装甲事实。没有宣称完整自车平移补偿、概率覆盖保证或实车效果。
- 本队原图/录像、个人配置、采样输出、`.deps/` 和构建缓存不提交；保留上游已有的公开 demo 与模型资产。默认关闭 G4 和样本采集，启用条件见运行文档。

## 来源与许可证

保留原 [MIT 许可证](LICENSE) 及 TongjiSuperPower 版权；详细来源和第三方资产说明见 [NOTICE.md](NOTICE.md)。历史框架和模块交接资料位于 [docs/predictive_roi](docs/predictive_roi/README.md)，其中“尚未实现”等历史文字按文档日期解释。当前协作入口是本页和新的接手文档，历史补丁不要重复应用到当前源码。
