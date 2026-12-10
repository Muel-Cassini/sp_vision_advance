# 上游自瞄链路复查、异步推理定位与 V4 效果评估

- **日期**：2026-12-09（Asia/Shanghai）
- **上游基线**：TongjiSuperPower/sp_vision_25，commit `bd9f5e798fa3c6dd3b483ae6627796afb41c608d`
- **本地对照**：本仓库 `main`（预测 ROI / V4 框架）
- **性质**：静态代码复查 + 结构估算。**没有编译、没有上车、没有硬件延迟或命中率数据。**
> 2026-12-10 说明：本文件的历史性能百分比/倍数不作为当前硬件预测。当前按旧装甲与 Steam 格式塔执行 [首轮部署方案](../deployment/ROUND1_LEGACY_GESTALT.md)；U 已有线程级异步，未接执行器的描述仅适用于 C/R。新屏缺失不阻塞旧板兼容实验。
> 2026-12-09 更新：U 路径已接入 `AsyncDetector`（独立 YOLO 线程 + 有界队列 + 结果年龄门控），见 `README.md`/`docs/RUNTIME.md`；本文第 2 节关于“V4 C/R 未接异步执行器”的结论仍然成立。

- **证据边界**：本文不构成验收结论；第 5 节的百分比是排期用的工程判断，不得当作实测结果对外引用。上游的 39.6% 命中率、10 s 击杀时间等数字属于上游自述，不是本仓库的实测。

---

## 0. 摘要

1. 上游 `sp_vision_25` 的主贡献不在检测，而在**决策/控制层**：轨迹视角理论 + TinyMPC 轨迹整形 + 出膛时刻开火判定。此前的 v1 方案（新装甲 + 预测 ROI）只覆盖感知层，这一半没有分析。
2. 上游的**异步推理**只有一个实现：`MultiThreadDetector`（`start_async()` + 队列）。它提升的是吞吐，不是命中率；本仓库 V4 主链**没有接入**，M09 的 `async_binding` 只是结果归属校验，不是执行器。
3. 本仓库 V4 相比上游，改的是**时间、几何、关联、提交、控制资格**这一层“地基”；代码已接进 `src/sentry.cpp`，但默认配置仍走 `upstream_reference`，C/R 链要等新装甲几何、时间标定和阈值齐了才会真正跑。所以“现在”≈原版；“接入后”主要是可靠性收益，命中率是条件性的，FPS 基本不变。

---

## 1. 上游 bd9f5e7 的决策/控制/全向感知复查

### 1.1 覆盖度对照

v1 文档《同济自瞄改进方案_新装甲少样本与预测ROI耦合_v1》的覆盖范围是检测、PnP、跟踪、ROI、图像时序、少样本训练与验收；它明确写了“Aimer／Shooter 使用更新后的目标按原逻辑工作”。也就是说，决策与控制层被整段留白。

| 主题 | v1 文档 | 本次复查 |
| --- | --- | --- |
| 检测 / YOLO / ROI / 输入尺寸 | 详细 | 38 类标签契约、`check_type` 语义过滤、ROI offset 还原 |
| 新装甲 / 少样本 / 训练 | 详细 | —（v1 已足够） |
| 图像–IMU 时序 | 详细 | 1 ms 偏移、队列插值与真实曝光不同步 |
| PnP / 几何 | 只提 `reproject_armor` | 15° 装甲倾角先验、140° yaw 搜索、平衡/前哨站特判 |
| 整车 EKF | 只提 R 随角度/距离调整 | 11 维模型、Q 分段、初始化先验、多板同帧更新、NIS 监控 |
| Aimer 决策 | 视为“原逻辑” | 锁定 ID、coming/leaving 角、飞行时间不动点迭代 |
| Shooter 开火 | 未提 | 旧启发式 vs 规划器开火 |
| 轨迹规划 / MPC | **未提** | 理论、实现、参数、数值边界 |
| 控制架构 / 协议 | 未提 | CBoard 8 字节 vs Gimbal 串口前馈、500 Hz 指令线程 |
| 全向感知 | 未提 | 4 路相机、优先级表、无敌过滤、`switching` 状态机 |
| 工具链 | 未提 | 回放、PlotJuggler、扫频响应测试 |

### 1.2 轨迹视角理论：上游的主贡献

（`readme.md` §4，246–321 行）

- 目标轨迹 `yaw_target(t)`：t 时刻“距云台最近的那块装甲”的方位角。
- 射击轨迹 `yaw_shoot(t) = yaw_target(t + t_fly)`：目标轨迹提前一个飞行时间。
- 云台轨迹 `yaw_gimbal(t)`：云台实际/规划角度。
- 命中率上限 = 两条轨迹的“重合段占比”；`击杀时间 = HP / (窗口占比 × 射频 × 单发伤害)`。
- 好自瞄 = 提高重合度；云台能力上限 = 最大加速度 = 电机扭矩 / 惯量。

它把“平移、低速小陀螺、高速小陀螺要写三套决策”的经验主义换成一个统一目标函数，参数收敛到 `max_acc / Q / R / fire_thresh / delay` 五个左右。

### 1.3 规划器：MPC 不是控制器，是“带加速度约束的轨迹整形器”

（`tasks/auto_aim/planner/planner.cpp`、`planner.hpp`）

- 采样 `DT = 10 ms`，`HALF_HORIZON = 50`，`HORIZON = 100`，即前后各 0.5 s、共 1 s 的对称窗。
- 参考轨迹：目标状态按 10 ms 前推，每一步用“最近装甲”重新算 `aim()`，中心差分求 yaw/pitch 速度（`get_trajectory`，183–204 行）。
- yaw、pitch 各一个双积分器 QP：状态 `[angle, vel]`，控制 `[acc]`，约束 `|u| ≤ max_acc`；TinyMPC/ADMM，`max_iter = 10`，`rho = 1.0`，`N = 100`。
- **`x0` 取参考轨迹第 0 步，不是实测云台状态**。所以它不是闭环 MPC，而是“把一条会突变的参考轨迹整形为加速度可行的平滑轨迹”。
- 指令取第 50 步（窗口中心，对应“现在要发的指令”），开火判定取第 52 步（指令时间 +20 ms）。
- 窗口向未来延伸 0.5 s，所以装甲切换点在优化窗内可见，QP 会**提前减速**过渡——这是 readme 说的“提前减速策略”，不是额外状态机。
- yaw/pitch 解耦成两个 2 状态 QP；readme 称求解 < 1 ms。

**数值感**（按 4 装甲、半径 0.2 m 估算，非代码实测）：

| 目标转速 | 距离 | 装甲切换周期 | 方位角速率峰值 | 所需角加速度峰值 |
| --- | --- | --- | --- | --- |
| 14 rad/s | 3 m | 0.112 s | ≈ 0.93 rad/s | ≈ 17 rad/s² |
| 14 rad/s | 2 m | 0.112 s | ≈ 1.40 rad/s | ≈ 25 rad/s² |
| 14 rad/s | 1 m | 0.112 s | ≈ 2.76 rad/s | ≈ 49 rad/s²（逼近 `max_yaw_acc = 50`） |
| 7 rad/s | 3 m | 0.224 s | ≈ 0.47 rad/s | ≈ 4 rad/s² |

`max_yaw_acc = 50` 在 3 m/14 rad/s 约有 3 倍余量，但贴脸 1 m 时几乎打满。这解释了为什么近距离是这套算法的边界，也说明 `max_yaw_acc` 应通过扫频/系统辨识标定，而不是拍脑袋。

**坑**：

1. 开火判定只比较“规划轨迹 vs 参考轨迹”，**不比较实测云台**。低层跟踪不好时它仍认为可以开火。
2. `plan()` 里飞行时间只预测一次；`Aimer` 里是 10 次不动点迭代。两条链路的提前量精度不一致。
3. 参考轨迹的“最近装甲”判据没有可见性/遮挡检查，只按到原点距离选；靠墙、部分遮挡要额外验证。

### 1.4 开火决策：比较的是“出膛那一刻”，不是“现在”

（`planner.cpp` 87–92 行）

```cpp
auto shoot_offset_ = 2;                      // 2 × 10 ms = 20 ms
plan.fire = hypot(traj(0, 52) - x(0, 52),
                  traj(2, 52) - x(0, 52)) < fire_thresh_;   // 0.003 rad
```

- 第 50 步是“现在要发的角”，第 52 步是“20 ms 后（子弹实际出膛时）云台计划角”；参考轨迹第 52 步正好是“20 ms 后出膛的子弹应该指向的提前角”。两者一致才开火。
- `fire_thresh = 0.003 rad ≈ 0.17°`。3 m 处小装甲半宽 0.0675 m 对应 `0.0225 rad`，阈值只有几何命中窗的 13%，非常保守——用命中率换击杀时间。
- 旧 `Shooter`（`shooter.cpp`）的判据是“指令突变 < 2×容差 + 实测云台跟上次指令的差 < 容差 + 瞄准点有效”，容差按距离分 5°/2°。这是典型的经验分段逻辑，和规划器开火完全不是一回事。
- readme 自己承认“该方案的前提是开火延迟无波动”。延迟抖动 10 ms，在 3 m/14 rad/s 下就是约 0.009 rad 的提前角误差，已经大于 `fire_thresh`。

### 1.5 两种控制架构：500 Hz 指令线程与“两种协议”

| 链路 | 入口 | 下位机 | 指令内容 | 决策 |
| --- | --- | --- | --- | --- |
| CBoard（哨兵走这条） | `src/sentry.cpp`、`src/sentry_multithread.cpp`、`src/standard.cpp` | CAN，8 字节 | 只有 yaw、pitch（+horizon_distance） | `Aimer` + `Shooter`，相机帧率 |
| Gimbal（MPC 走这条） | `src/standard_mpc.cpp`、`src/auto_aim_debug_mpc.cpp` | 串口，≤64 字节（带 vel/acc） | yaw、yaw_vel、yaw_acc、pitch、pitch_vel、pitch_acc | `Planner`，100 Hz 独立线程 |

`multithread::CommandGener` 是第三种模式：视觉线程只把最新 `Target` 丢进队列，**500 Hz 线程**用 `to_now=true` 把目标外推到当前时刻再算指令（`commandgener.cpp` 55–68 行，`sleep 2 ms`）。它解决“相机 60–100 fps、云台控制需要更高更新率”的抖动，而且不需要下位机改协议。

**注意**：`src/standard.cpp` 创建了 `Shooter` 但主循环从未调用，`command.shoot` 恒为 false（`standard.cpp` 57–79 行）。要参考请用 `sentry.cpp` 或 `mt_standard.cpp`。

### 1.6 整车 EKF：11 维、矩形布局、多板同帧更新

（`target.cpp`）

- 状态 `[x, vx, y, vy, z, vz, yaw, w, r, l, h]`，共 11 维。
- 4 装甲板按 `yaw + id·90°` 分布；**1、3 号板用 `r + l` 和 `z + h`**，0、2 号用 `r` 和 `z`——不假设车体是正方形，而是在线估计前后/左右半径差 `l` 与高度差 `h`。
- 过程噪声：piecewise white noise，普通目标 `v1 = 100`（加速度方差）、`v2 = 400`（角加速度方差）；前哨站 `v1 = 10`、`v2 = 0.1`。
- 前哨站转速约束：收敛后 `|w| > 2` 时钳到 ±2.51 rad/s。
- 观测噪声 R 是**各向异性启发式**：yaw/pitch 固定 `4e-3`；距离噪声 `log(|Δangle| + 1) + 1`；角度噪声 `log(distance)/200 + 0.09`（`target.cpp` 191–199 行）。不是几何推导，是调出来的。
- 初始化先验按兵种写死：平衡 2 板 `r = 0.2`；前哨站 3 板 `r = 0.2765`；基地 3 板 `r = 0.3205`；普通 4 板 `r = 0.2`，并各带一组 `P0`（`tracker.cpp` `set_target`）。
- **多板同帧更新**：`Tracker::update_target` 会把同一帧里所有“同名同型”的装甲都送进 `Target::update`（`tracker.cpp` 266–292 行）。一帧看到 2–3 块板时，EKF 会做 2–3 次顺序更新，而不是只取一块。

**一致性监控**（`extended_kalman_filter.cpp`）：

- 协方差用 Joseph 形式 `P = (I-KH)P(I-KH)^T + KRK^T`，数值稳定性好。
- 每次 update 计算 NIS/NEES，`recent_nis_failures` 保留最近 100 帧；`Tracker` 里若失败占比 ≥ 40% 直接判 `lost`（`tracker.cpp` 84–92 行）。
- **坑**：注释写“自由度 = 4，置信水平 95%”，但阈值取的是 `0.711`；χ²(4) 的 95% 分位是 **9.49**。0.711 是 χ²(4) 的 5% 分位。而且 NIS 用的是更新后残差与后验 P，不是标准的事前 NIS。所以这个检验只能当启发式。本仓库已在 `observation/association.cpp` 用 χ²(4) 分位反解修正。
- `isinit`、`switch_count_` 是死代码（只写不读）。

### 1.7 PnP：15° 装甲倾角先验 + 140° yaw 搜索

（`solver.cpp`）

- 四点 IPPE 求初始位姿。
- 重投影时给装甲一个**固定俯仰**：普通装甲 `+15°`，前哨站 `-15°`（`reproject_armor`，96 行）。
- 以云台 yaw 为中心，在 ±70° 内按 1° 步长搜索 yaw，取 4 角点重投影距离和最小者（`optimize_yaw`，196–215 行），原始值保留在 `yaw_raw`。
- 平衡机器人（大装甲 3/4/5）**跳过** yaw 优化，因为 15° 俯仰假设不成立（82–87 行）。

**为什么值钱**：小装甲接近正对时，PnP 的 yaw 几乎不可观，直接喂 EKF 会跳。固定倾角 + 一维搜索把 yaw 变成“与角点几何一致”的估计。**坑**：15° 是赛季硬编码；新赛季安装角一变，`reproject_armor`、`optimize_yaw`、`oupost_reprojection_error` 全要同步改，否则误差不会报错、只会悄悄变大。另外每块装甲 140 次 `projectPoints` 是 CPU 大头，改粗到细（约 38 次）可以显著降 P。

### 1.8 传统 Aimer：三个仍然值得抄的战术细节

（`aimer.cpp`）

- **飞行时间不动点迭代**：最多 10 次，相邻两次 `fly_time` 差 < 1 ms 收敛；每次迭代重选瞄准点再解弹道（120–160 行）。规划器没有这一步，只预测一次。
- **锁定 ID**：目标不转或慢转时，若两块板都落在 ±60° 内，锁定其中一块，防止在 45° 附近来回切（181–188 行）。
- **coming / leaving 角**：小陀螺时只打“正在转过来”的板——`w > 0` 时要求 `delta_angle < leaving_angle`，`w < 0` 时对称；前哨站用 70°/30°，普通目标用配置的 60°/20°（192–205 行）。
- 左右枪口偏置：`left_yaw_offset` / `right_yaw_offset`，配合 `io::ShootMode`，给双枪管/偏置安装用。
- **坑**：`target.ekf_x()[7] > decision_speed_` 没取绝对值（`aimer.cpp` 41 行），负转速会被判成低速；`Planner` 那边是 `std::abs(...)`。本仓库已用 `evaluate_rotation_regime` 统一。

### 1.9 全向感知：哨兵的现成骨架

- `sentry.cpp`：主相机 + 后相机 + 2 路 USB；跟踪丢失时 `Decider::decide` 轮流读 3 路（每帧一路），把装甲中心归一化坐标映射成 `delta_yaw/delta_pitch`，直接给云台“转过去看”的指令（`decider.cpp` 27–69 行）。
- 安装角/视场硬编码：左相机 `+62°`、右相机 `-62°`、后相机 `170°`；后相机 FOV 用 `54.2°/44.5°`，左右用配置里的 `new_fov_h/new_fov_v`（`delta_angle`，110–130 行）。
- `sentry_multithread.cpp`：4 路 USB 各配一个独立 `YOLO` 实例 + 线程（`Perceptron`），结果进 `DetectionResult` 队列；`Tracker` 增加 `switching` 状态：全向相机发现更高优先级目标 → 转过去 → 主相机看到同优先级 → `detecting`（`tracker.cpp` 143–160 行）。
- 优先级表 `mode1/mode2`、无敌装甲过滤（ROS2 `enemy_status`）、导航可指定目标（`autoaim_target`，主程序里默认注释）、`target_info` 回传（`decider.cpp` 155–243 行）。
- **坑**：安装角、FOV 全是硬编码/配置，换车就要重标；4 个 YOLO 实例的显存/GPU 争用要实测；`decide()` 在主循环里同步读 USB 相机会阻塞主链路。

### 1.10 检测契约、弹道与工具链

- `armor_properties`（`armor.hpp` 52–65 行）是 `Color × ArmorName × ArmorType` 的 38 元组表，`class_id` 就是下标；包含 `extinguish`（熄灭）和 `purple`（基地紫）。
- YOLO11 直接输出 38 类 + 4 关键点，`class_num_ = 38` 硬编码；YOLOv8 走“检测 + `Classifier` 二段式”。
- `check_type` 用规则做语义过滤：小装甲不可能是 1 号/基地；大装甲不可能是 2 号/哨兵/前哨站（`yolo11.cpp` 189–200 行）。
- 弹道：闭式抛物线，两个 pitch 取飞行时间短的（低伸）；`g = 9.7833`；`v0` 越界钳位（`Planner` 是 `<10 || >25 → 22`，`Aimer` 是 `<14 → 23`，两处不一致）。
- 工具链：`Plotter` UDP JSON → PlotJuggler 9870；`Recorder` 视频 + `<t> <w> <x> <y> <z>`，30 fps 异步写；`auto_aim_test` 回放；`planner_test_offline` 合成目标；`gimbal_response_test` 三角/正弦扫频；`minimum_vision_system` 最小闭环。

### 1.11 上游代码级问题清单

| 级别 | 位置 | 问题 | 影响 |
| --- | --- | --- | --- |
| 高 | `src/standard.cpp` | 创建 `Shooter` 但主循环从未调用，`shoot` 恒 false | 照抄会“只瞄不打” |
| 高 | `planner.cpp` 87–92 | 开火只比较规划轨迹 vs 参考轨迹，不看实测云台 | 低层跟踪差时仍判定可开火 |
| 高 | `io/cboard.*` | 8 字节协议只有 yaw/pitch，无 vel/acc | `Planner` 无法直接上哨兵 |
| 中 | `extended_kalman_filter.cpp` 66 | NIS 阈值 0.711 与注释 χ²(4) 95% = 9.49 不符；且用后验残差/后验 P | 一致性监控只能当启发式 |
| 中 | `solver.cpp` 96 | 15° 装甲倾角硬编码 | 新装甲安装角变化时静默失准 |
| 中 | `decider.cpp` 110–130 | 相机安装角 62°/−62°/170° 硬编码 | 换车必改，易漏 |
| 中 | `aimer.cpp` 41 | `ekf_x()[7] > decision_speed_` 未取 abs | 负转速判成低速 |
| 中 | `aimer.cpp` / `planner.cpp` | 弹速钳位规则不一致（<14→23 vs <10||>25→22） | 两条链路行为不同 |
| 低 | `solver.cpp` | `SJTU_cost`、`oupost_reprojection_error` 未被调用 | 死代码，易误导 |
| 低 | `voter.cpp` | `auto_aim::Voter` 未被使用 | 死代码 |
| 低 | `target.hpp` | `isinit` 永远为 false；`switch_count_` 只写不读 | 死代码 |
| 低 | `buff_aimer.cpp` | `angle_changed` 使用了未初始化的 `yaw/pitch` | 未定义行为（当前未被使用） |
| 低 | `solver.cpp` `world2pixel` | 把 3×3 旋转矩阵直接当 `rvec` 传给 `projectPoints` | 仅 `handeye_test` 使用，疑似错误 |
| 低 | `mt_standard.cpp` | 非自瞄模式下 `detect_thread` 空转 | CPU 占用 |
| 低 | `perceptron.cpp` | 4 个独立 YOLO 实例 | 显存/GPU 争用，需实测 |

---

## 2. 异步推理：是哪一段、收益多少、为什么还没接

### 2.1 定位

全仓库唯一真正调用 `infer_request.start_async()` 的地方是 `tasks/auto_aim/multithread/mt_detector.cpp` 的 `MultiThreadDetector`（第 61 行）。

- 相机线程：`camera.read` → resize → `start_async()` → 把 `(img, t, InferRequest)` 塞进容量 16 的队列（`mt_detector.hpp` 第 37 行）。
- 主线程：`pop()` → `wait()` → postprocess → `Tracker::track`。
- 采集和推理重叠，队列里可以同时有多个 in-flight request；模型编译用 `THROUGHPUT` 而不是 `LATENCY`（第 38 行）。
- 使用它的入口：`src/mt_standard.cpp`、`src/mt_auto_aim_debug.cpp`、`tests/minimum_vision_system.cpp`。`src/sentry.cpp` 和 `src/sentry_multithread.cpp` 都没有用它。

### 2.2 收益模型

设 C = 相机帧间隔，I = 推理，P = 后处理 + 跟踪 + PnP + 决策：

- 同步周期 ≈ `max(C, I+P)`
- async 周期 ≈ `max(C, I, P)`
- async 增量 = `(I+P) / max(I, P)`

| I（推理） | P（后处理/跟踪/PnP） | async 增量 |
| --- | --- | --- |
| 12 ms | 6 ms | 1.5× |
| 10 ms | 10 ms | 2.0× |
| 15 ms | 5 ms | 1.33× |
| 12 ms | 3 ms | 1.25× |

只有 **I≈P** 才接近 2×。上游的 P 不小：`Solver::optimize_yaw` 每块装甲 140 次 `projectPoints`，1–2 块板约 2–5 ms。所以 1.4–1.8× 是合理区间，但这是**吞吐/FPS**，不是命中率。

两个会让“100%”失效的条件：

1. **相机实际跑不到 150 fps**。`hikrobot.cpp` 设了 `MV_CC_SetFrameRate(handle_, 150)`，但 1440×1080 下实际帧率、`cvtColor` 在采集线程的开销都要实测；如果实际只有 60 fps（C=16.7 ms），async 会被相机卡住，增量可能只剩 1.1–1.3×。
2. **以后上 320 输入档位**。I 降到 1/3–1/4 后，async 增量会缩到 1.2–1.4×（变成 P-bound）。那时两者才开始互相替代；现在（固定 640）它们不冲突。

### 2.3 为什么 V4 主链没有接

1. **主链是同步的**：`sentry.cpp` 走 `FrameProcessor::process`，`frame_processor.cpp` 第 312 行 `roi::detect_prepared_frame(...)` 等推理完成才做关联、提交、跟踪。
2. **`MultiThreadDetector` 只活在旧入口**：`mt_standard.cpp`、`mt_auto_aim_debug.cpp`，这两个是上游旧链路（Aimer/Shooter，没有 V4/ROI）。
3. **M09 的 `async_binding` 不是执行器**：`tasks/auto_aim/roi/async_binding.cpp` 文件头明确写“本文件不实现多线程执行器”，它只判断一个已完成结果是否属于它自己的 job。这是给未来异步准备的防串帧门。

不能直接把 `mt_detector` 插进 V4：V4 的每帧检测带 `FrameKey`、ROI plan、`FrameTransform`、权重 key、几何版本、variant；旧的 `MultiThreadDetector` 默认全图 640、没有 frame key/transform，`postprocess` 注释还写着“暂不支持 ROI”。直接换过去，轻则 ROI 失效，重则旧帧结果套到新状态上。

### 2.4 接入的两条路径

- **最小版**：只对 C 路径的全图检测做异步（ROI 关），复用旧 postprocess，先拿吞吐。
- **正确版**：在 `FrameProcessor` 里做 job 队列——`prepare_frame` 时冻结“图像 + plan + transform + config + 权重/几何/variant”，推理完成回来先过 `validate_async_result_binding`，过期/乱序直接丢，再进关联/提交。

收益仍是吞吐 1.3–1.8×，不是命中率。V4 把 P（几何/关联/提交）做大了，理论上 async 的增益会更明显一点，但前提是执行器写对，别把旧帧喂给新状态。

---

## 3. 本仓库 V4 相比上游改了什么

生产代码约 1.5 万行（含修改），测试与交付物约 7.7 万行；中央 CTest 132 项注册、131 Passed、1 Skipped、0 Failed（2026-12-09，新增 `async_detector_compile` 后）。

| 层 | 上游原版 | 本仓库 V4 |
| --- | --- | --- |
| 时间/帧 | `imu_at(timestamp - 1ms)`；无曝光/样本证据；丢帧、重复帧没有“资格”概念 | `FrameKey`、SDK 返回/曝光/IMU 样本时间分离、`ImuHistory`、`LatestFrameMailbox`；检测/更新/裁剪/控制四种许可分开 |
| 几何/PnP | IPPE + 固定 15° 倾角 + 140° yaw 搜索；常数散落在 Solver | geometry catalog、物理点 ID、2/3/4 板模型、初始化规则、checked PnP（深度/重投影/多解） |
| 关联/提交 | 按角度挑 id；同一观测可能重复消费；拒绝后仍续期 | 整帧一对一关联、NIS χ²(4)=9.488 门控、R 与门控/后验共用、单帧唯一提交、失败不消费不续期 |
| EKF | 前哨站先传播后限速；`convergened()` 有副作用 | 共享传播内核、先限速再传播、11 维只读快照、commit ledger |
| 控制 | Aimer 读 signed `w`（负转速误判）；Shooter 旧判据 | 旋转区间取 `abs`、shoot mode、控制资格继承、跳过帧不能重新获得控制 |
| ROI/实验 | 静态 `use_roi`；没有归因 | predictor/scheduler/crop/restore、单次推理预算、全图回退、U/C/R 回放、阶段耗时 |

### 3.1 已修的上游 bug

- NIS 阈值 0.711 → χ²(4) 分位反解（95% 约 9.488）。
- Aimer 负转速用 `std::abs`/`evaluate_rotation_regime`。
- 前哨站先限速再传播（原实现先积分后限速）。
- 时间 `-1ms` 在 corrected 路径改为带证据的时间映射。
- 重复消费、拒绝后仍续期、错帧/重复帧重新获得控制。
- `src/sentry.cpp` 实际入口可编译（原 `issue.path` 错误）。

### 3.2 没有改的

- 检测模型、YOLO 结构、`armor_properties` 的 38 类语义。
- 云台控制：Aimer/Shooter 的行为、26 ms 延迟参数、CBoard 协议。
- 帧率架构：U 已新增线程级 async；C/R 尚无执行器，sentry 未接 500 Hz `CommandGener` 或 `Planner`。
- 新装甲资产：没有新模型/新几何/新标定。

---

## 4. 什么还没接入

### 4.1 默认仍是原版

`configs/sentry.yaml` 没有 `pipeline` 段，`load_runtime_config` 默认 `upstream_reference`；`configs/predictive_roi.review.yaml` 是审阅样例，`max_reprojection_error_px`、`class_compatibility_policy_key`、`geometry.definitions`、`initialization.model_rules` 全是 null/空，启动校验会直接拒绝。

**所以现在部署的还是原版行为；V4 的 C/R 链要等资产齐了才会真正跑。**

### 4.2 开关默认关闭

| 项 | 默认 | 缺什么 |
| --- | --- | --- |
| C 修正基线 | 默认不跑 | `profile/revision`、`frame_policy`、重投影阈值、类别策略、几何定义、初始化规则、时间证据 |
| R 预测 ROI | `enabled:false` | 上述 + 支撑点/后端 ROI 能力/标定 |
| 320 输入档位 | `input_schedule.enabled:false`、`variants:[]` | 320 模型、解码、预热、标定 |
| 不确定度边界 | `false` | 像素误差标定 |
| 校准 R | `false` | 独立定位误差数据 |
| G4 局部定位 | `false` | 模型/标签/预算 |
| 数据采样/场次 | `false` | `session_key`、独立拍摄场次 |

### 4.3 资产与标定缺失

- 新装甲的物理点、尺寸、安装角、装甲数量、点序、刷新方式。
- 时间偏移 `dc/di`（SDK 返回 − 曝光、IMU 采样 − CAN 接收）及误差界。
- 重投影拒绝阈值、类别兼容策略、标定资产 key。
- 新装甲训练数据/权重；320 模型；局部定位模型；独立定位误差标定。

### 4.4 验证缺失

- 完整 U/C 同场次行为回归（当前唯一跳过项）。
- C/R 固定输入比较（首次发现、漏检段、切板、错误关联、恢复时间、观测年龄）。
- 真实录像、独立标签、目标硬件 P50/P95/P99、Linux 整车 CAN/ROS/厂商 SDK、实车命中率。

### 4.5 其他未接

- 异步执行器（M09 只有校验接口）。
- 500 Hz `CommandGener` 进 sentry。
- `Planner`/MPC（需要 CBoard 加 vel/acc 协议）。
- 入口硬编码：`src/sentry.cpp` 里 `request.frame.calibration_key = "standard3"`，换车/换标定要改代码，应移到配置。

---

## 5. 接入后预计效果

### 5.1 证据边界

方案自己的文档明确：**没有已验证的精度、命中率或实车提速结论**（见 `README.md`、`docs/validation/2026-12-05.md`）。下面的百分比是**排期和风险沟通用的工程判断，不是实测，不得作为验收结论或对外材料引用**。

### 5.2 维度表

| 维度 | 预计 | 置信度 | 说明 |
| --- | --- | --- | --- |
| 失效模式 | 明显减少 | 中高 | 修了 6 类已知 bug；但门控更严可能让 `lost` 更频繁 |
| 命中率 | 无可信数值预期，待同场次实测 | 未测 | 不换检测模型、不换云台控制，只修时间/关联/提交；须复核 delay，历史百分点估计撤回 |
| 端到端延迟 | 按各阶段测量，可能改善或退化 | 未测 | 取决于时间依据、排队和资源竞争；旧 delay 可能已吸收部分误差 |
| FPS | ≈0 | 高 | 固定 640，ROI 不改张量大小 |
| 新装甲/小装甲 | 当前 0；资产+ROI 开启后才有条件收益 | 中 | ROI 默认关 |
| 可诊断性/可复现性 | 明显提升 | 高 | 阶段耗时、U/C/R 回放、采样、131 项验收 |

### 5.3 三档情景

- **保守**（原版已调好）：命中率持平，丢目标/发散减少，FPS 持平 → 主要是可靠性收益。
- **存在时间/关联系统误差**：修复有潜在收益，幅度须由已知误差注入与同场次实测确定。
- **乐观**（新装甲资产 + ROI + 320 + 标定 + 实车调参全部到位）：远距离/小目标改善，但这是检测资产和输入档位的功劳，不是 V4 本身。

### 5.4 最大风险：延迟“双重补偿”

V4 改了时间基准，而 `high_speed_delay_time = 26 ms` 是原版按 `timestamp - 1ms` 调出来的。开 C 后不重调，会“双重补偿”，越开越偏。这是最容易把“提升”做成“回退”的地方。

### 5.5 建议的测量顺序

1. 测 `dc/di`（曝光/SDK 返回、IMU 采样/CAN 接收），产出 `evidence_key` 和误差界。
2. 测重投影误差分布，定 `max_reprojection_error_px`；确认类别兼容策略。
3. 用锁定场次跑 **U vs C** 同场次回放，比较首次发现、漏检段、切板、错误关联、观测年龄。
4. C 稳定后再开 R（`predictive_roi.enabled=true`），做 **C vs R** 固定输入比较。
5. 最后评估 320/不确定度/局部定位；FPS 那条线单独做 async，不要和 V4 混算。

---

## 6. 一句话结论

上游的“好东西”主要不在检测，而在**轨迹规划、EKF 细节、全向感知和 500 Hz 指令架构**；本仓库 V4 把时间、几何、关联、提交这些“会静默出错”的地方改成“会显式拒绝”，这是可靠性和可归因的收益。命中率要靠时间标定、检测资产和云台；FPS 要靠 async 或 320，不是 V4。现在部署仍是原版，别把“代码已写”当成“效果已到”。

---

## 附录：关键参数（上游配置）

| 参数 | sentry.yaml | standard4.yaml | 说明 |
| --- | --- | --- | --- |
| `min_detect_count` | 5 | — | 连续 5 帧才 tracking |
| `max_temp_lost_count` | 25 | — | 普通目标短暂丢失上限 |
| `outpost_max_temp_lost_count` | 75 | — | 前哨站更宽容 |
| `decision_speed` | 10 rad/s | 8 rad/s | 高低速延迟切换 |
| `high/low_speed_delay_time` | 0.026 / 0.010 s | 0.015 / 0.015 s | 控制延迟补偿 |
| `comming_angle / leaving_angle` | 60° / 20° | — | 小陀螺选板 |
| `first/second_tolerance` | 5° / 2° | — | 旧 Shooter 距离容差 |
| `fire_thresh` | — | 0.003 rad | 规划器开火阈值 |
| `max_yaw_acc / max_pitch_acc` | — | 50 / 100 rad/s² | QP 约束 |
| `Q_yaw / R_yaw` | — | [9e6, 0] / [1] | 位置权重极大，速度不罚 |
| `Q_pitch / R_pitch` | — | [9e6, 0] / [1] | 同上 |

> 注：`Q` 的速度项为 0、位置项 9e6、`R = 1`，意味着 QP 在加速度约束内几乎“贴着参考轨迹走”，本质是约束平滑，不是带速度惩罚的跟踪。调参时改 `max_acc` 比改 Q/R 更直接。

## 参考

- 上游：<https://github.com/TongjiSuperPower/sp_vision_25/tree/bd9f5e798fa3c6dd3b483ae6627796afb41c608d>
- 本仓库当前验证记录：[../validation/2026-12-05.md](../validation/2026-12-05.md)
- 交接与模块地图：[../HANDOFF.md](../HANDOFF.md)
- 下一步任务：[../NEXT_STEPS.md](../NEXT_STEPS.md)
- 预测 ROI 设计与边界：[../predictive_roi/README.md](../predictive_roi/README.md)
