# 同济上游未完全检查清单

- **上游基线**：TongjiSuperPower/sp_vision_25，commit `bd9f5e798fa3c6dd3b483ae6627796afb41c608d`
- **日期**：2026-12-09
- **性质**：阅读/排期清单，不是验收结论。除 U 路径异步检测外，本仓库没有把这些模块真正落地或实测。
- **关联**：[上游复查与 V4 效果评估](2026-12-09_upstream_review_and_v4_assessment.md)、[变更记录](../CHANGELOG.md)

> 2026-12-10：当前首轮改为旧装甲与 Steam 格式塔，见 [部署方案](../deployment/ROUND1_LEGACY_GESTALT.md)。C/R 执行器与接口可先用已核验旧板资产实现；新屏只阻塞新屏效果验证。文中速度倍数是历史假设，不是本硬件预期。

## 先说结论

目前已确认“值得继续挖”的高价值项集中在五处：

1. **轨迹规划器 / TinyMPC**：把决策从分段经验变成“云台轨迹贴射击轨迹”，带加速度约束和提前减速。
2. **出膛时刻开火判定**：用 `t_fire` 后的规划角 vs 射击提前角，替代“位置误差 + 距离容差”。
3. **整车 EKF 的工程细节**：11 维、矩形布局 `l/h`、Q 分段、前哨站限速、NIS 窗口。
4. **PnP 的 15° 倾角先验 + 140° yaw 搜索**：解决小装甲正对时 yaw 不可观。
5. **全向感知**：4 路相机、优先级、无敌过滤、`switching` 状态机。

但除了 V4 的时间/关联/提交修复和 U 路径异步，**以上都没有真正上车或做过 A/B**。下面按优先级列出“还没吃透/没落地”的部分。

## P0：直接影响 2027 哨兵性能或部署

| 项 | 位置 | 为什么值得 | 当前状态 / 下一步 |
| --- | --- | --- | --- |
| C/R 异步执行器 | `runtime/frame_processor.cpp`、`roi/network.hpp` | U 路径已异步，但 V4 主链仍同步；C/R 才是改良主线 | 未实现；先用已核验旧板兼容资产接入，再验证新屏 |
| PnP yaw 搜索优化 | `solver.cpp` `optimize_yaw` | 旧 PnP 每块装甲 140 次投影评估；粗到细可能减少评估次数 | 未做；先测旧路径占比。当前 C/R 使用受检 IPPE 多解，不直接调用这套搜索，不能套同一提速估计 |
| 500 Hz 指令线程 | `multithread/commandgener.cpp` | 视觉 60–100 fps，云台控制可 500 Hz；解决帧率抖动 | 已读，未接 sentry；可先做“位置指令 500 Hz 外推”，再谈 CBoard 加 vel/acc |
| 新装甲 confirmed 几何 | `configs/`、`core/geometry` | C/R 启动的硬前提：物点、尺寸、安装角、装甲数、点序 | 缺资产；需官方定义或实物测量，不能猜 |
| 相机实际帧率 | `io/hikrobot/hikrobot.cpp` | `MV_CC_SetFrameRate(150)` 不等于实际 150 fps；`cvtColor` 在采集线程很吃 CPU，直接决定异步上限 | 未测；上车记录帧间隔与 `t_capture` |

## P1：值得做 A/B，但依赖资产或整机

| 项 | 位置 | 为什么值得 | 当前状态 / 下一步 |
| --- | --- | --- | --- |
| 规划器 vs Aimer | `planner/` | 统一平移/小陀螺/高速决策，减少分段参数；readme 自述击杀 10 s（300HP、14 rad/s、2 m） | 代码已读；用 `planner_test_offline` 和录像回放做 A/B |
| 开火判定 | `planner.cpp` 87–92 | `fire_thresh=0.003 rad` 比几何命中窗保守约 7 倍；延迟敏感 | 未移植；先测 `t_fire` 抖动，再扫 `shoot_offset` |
| 整车 EKF 现场标定 | `target.cpp`、`observation/quality.cpp` | V4 修了 NIS 阈值，但 Q/R、初始先验、多板更新没有现场数据 | 软件已改；需真实轨迹/独立标签 |
| 全向感知闭环 | `omniperception/decider.*`、`perceptron.*` | 4 路相机 + 优先级 + 无敌过滤 + `switching`，对应 2027 “全向感知自瞄” | 已读，未接 V4/sentry；先做主相机 + 后相机两路 |
| Request 级异步 | `multithread/mt_detector.cpp` | `start_async` + 多 in-flight 可再填 GPU 气泡；我们目前是线程级 | 未实现；注意输入生命周期（上游有悬垂隐患） |
| 多板同帧更新 | `tracker.cpp` `update_target` | 一帧 2–3 块板顺序更新，可能提升收敛；也可能重复计数 | V4 已保留；需回放验证 |

## P2：尚未细看，可能有增量

| 项 | 位置 | 为什么值得 | 当前状态 |
| --- | --- | --- | --- |
| 打符 RANSAC 正弦拟合 | `tools/ransac_sine_fitter.*`、`auto_buff/` | 大符转速随机，RANSAC + EKF 相位模型；思路可迁移到移动目标 | 未细看 |
| 打符 MPC | `auto_buff/buff_aimer.cpp` | 复用 `auto_aim::Plan` 和轨迹规划，打符也走前馈 | 未细看 |
| 工具链 | `tools/plotter.*`、`recorder.*`、`tests/` | PlotJuggler、avi+四元数回放、扫频响应测试，是调参和回归的基础 | 已读，未全面使用 |
| 其他入口差异 | `src/standard.cpp`、`sentry_bp.cpp`、`uav.cpp`、`mt_auto_aim_debug.cpp` | “同仓库不同兵种”的调度/线程模型；`standard.cpp` 甚至没有调用 Shooter | 部分检查 |
| 标定工具 | `calibration/` | 相机内参、手眼、世界系手眼；换车/换相机必用 | 未检查 |
| 死代码/小 bug | `solver.cpp` `world2pixel`、`SJTU_cost`、`Voter`、`isinit`、弹速钳位 | 不影响主链，但会误导二次开发 | 已记录，低优先级 |

## 已检查但仍有疑问

- `MV_CC_SetFrameRate(150)` 在 1440×1080、Bayer 8-bit、`cvtColor` 下的真实帧率与 CPU 占用；这是 U 异步能不能到 1.5× 的关键。
- 规划器开火只看“规划轨迹 vs 参考轨迹”，不看实测云台；低层跟踪差时是否仍会开火，需要上车验证。
- V4 把 NIS 阈值从 0.711 修到 χ²(4) 的 9.488，但 R 仍是启发式；门控行为变化须用真实 NIS 分布、误关联和失锁率验证，不能把更大的上阈值解释为门控变严。
- 15° 装甲倾角先验对新赛季是否成立；不成立时 PnP yaw 会静默偏。
- `standard.cpp` 不调用 `Shooter`，`shoot` 恒 false；不能拿它当步兵模板。
- 上游 `mt_detector` 的 `input` 局部 Mat 生命周期隐患；我们的 `AsyncDetector` 已通过 `img.clone()` 规避，但 request 级异步仍要重新处理。

## 建议的检查顺序

1. **先量 U 异步**：修正 dropped 计数并补退出/阻塞验收，记录有效 FPS、阶段耗时与观测年龄；不预设 1.3–1.8×。
2. **再降 `T`**：粗到细 yaw 搜索，测 `T` 变化；这可能比继续加异步更划算。
3. **补 C/R 资产与接口**：首轮使用旧板兼容几何、时间依据与重投影阈值，先打通 Steam 数据接口与同步 C/R，再验证执行器。
4. **做规划器/开火 A/B**：同录像、同目标、同云台，比较击杀时间、命中率、开火占空比。
5. **接全向感知**：主相机 + 后相机两路起步，再扩 4 路。
6. **最后再谈 500 Hz / vel-acc 前馈**：需要电控协议配合。

> 这份清单会随着资产到位和实车数据更新；任何“已提升 X%”都必须来自同场次 A/B，不能用静态阅读替代。
