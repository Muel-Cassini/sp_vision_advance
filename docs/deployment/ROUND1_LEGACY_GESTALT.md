# 首轮部署方案：旧装甲、i7-13620H 与 Steam 格式塔

日期：2026-12-10（Asia/Shanghai）。状态：**部署与实现交接方案；仿真适配、C/R 异步执行器和目标机验收尚未完成**。本次记录方案，不把待实现入口写成可运行程序。

## 1. 首轮交付与边界

首轮只比较三个改进：预测 ROI（固定 640 输入）、有依据的图像/姿态时间对齐、最新帧异步调度。继续使用旧装甲 YOLO 权重、PnP、整车 EKF、Aimer、Shooter；不在同一轮增加局部定位网络、320 档、校准 R、额外多摄推理、MPC 改造或自车平移补偿。

目标是获得可信的闭环比较和延迟测量，检验小装甲是否更稳定、动态误差是否减少、过载时观测是否更新鲜。没有已验证的提速、准确率或命中率提升，不用历史分析中的百分比作为本硬件预期。

交付入口：本方案、[验收与实验矩阵](ROUND1_ACCEPTANCE.md)、[跨电脑交接清单](ROUND1_HANDOFF.md)、[场次清单模板](round1_session.template.json)。模板不是运行时配置，不能传给 `sentry`。

## 2. 已知设备与待确认项

| 项 | 已知信息 | 部署时要补的证据 |
| --- | --- | --- |
| 视觉计算机 | i7-13620H，32 GB 双通道，Intel UHD 64 EU；用户提供设备表 | 操作系统、GPU 驱动、实际 CPU/GPU 设备、供电/散热、导航并行负载 |
| 主相机 | 海康 MV-CS016-10UC，1440×1080，全局快门、USB3；标称满幅 Bayer RG8 最高 249.1 fps | 实际帧间隔、曝光、SDK 返回延迟、镜头与内外参；标称帧率不作为实测 |
| 导航 | MID-360，带 IMU | 首轮仅作为并行负载和后续接口，不直接替换云台 IMU |
| 电控 | 双 STM32F405 | 云台电机/惯量、姿态来源、反馈频率、CAN/串口协议、ShootMode、时间语义 |
| 底盘 | M3508 | 该电机参数不等于云台的加速度能力 |
| 仿真 | 用户确认使用 Steam 版“格式塔” | 按自瞄上下文暂指向《格式塔系统》AppID 4007690，另一台电脑核对名称/AppID、BuildID、分支、OS、图形硬件 |
| 运行拓扑 | 另一台电脑接入仿真 | 游戏和视觉是否同机、是否另接 Linux 视觉机、链路带宽，均未确认 |

旧装甲与新点阵屏是两个资产分支。本轮可用旧模型推进完整执行器和仿真接口，不需要等待新屏定型；不把旧尺寸、15° 倾角、关键点语义或装甲数作为新屏事实。

## 3. 当前代码能做什么

| 模块 | 当前状态 | 与本次部署的关系 |
| --- | --- | --- |
| `src/sentry.cpp` | 有真实硬件 I/O；U 路径可异步；C/R 同步 | 会构造 CAN/ROS/相机等对象，不能直接拿它连接游戏 |
| `runtime/FrameProcessor::process` | C/R 同步编排已有实现 | 仿真适配优先复用此处，保持一帧一次主检测/正式事务 |
| `roi::InferenceJob` / `validate_async_result_binding` | 所有权与来源校验已有 | 没有 C/R 执行器，不能仅凭此接口宣称已经异步 |
| U `AsyncDetector` | 独立 YOLO 线程、有界 FIFO、输出年龄门控 | 当前示例 queue_size=4；只完成编译验收，需补运行行为验收 |
| 几何、时间与初始化配置 | 解析/校验已有；review 样例留空 | 不能直接使用 review 样例或合成测试资产启动设备/游戏 |
| 格式塔桥、仿真入口、Windows 根工程移植 | 本仓库没有实现 | 属于接入工作，本文不提供不存在的启动命令 |
| 离线 CTest | 已有 macOS 软件测试 | 不代表 Windows、Intel GPU、Steam 或实车通过 |

可复用路径见 [架构](../ARCHITECTURE.md)、[运行配置](../RUNTIME.md)、[构建](../BUILD_AND_TEST.md)。原有 M00–M10 补丁已经集成，不要重复应用。

## 4. 格式塔接口先核查，避免选错接法

Steam 商店确认游戏身份，不证明某一版本提供外部相机/控制接口。可参考公开的 [ChangeClock 桥接仓库](https://github.com/ChangeClock/sp_vision_25_gestalt_system_bridge/tree/1a413be151c9fa26266884035cde955a484e2388)，本次只核查了其接口文档与头文件，没有编译运行或合并其代码。

该参考桥描述的是 Windows 同机共享内存图像与同帧相机元数据，控制通道位于本机回环。它依赖特定游戏能力；不能推断 Steam 当前 BuildID 与它兼容。其 Preview/开发构建说明不能直接当成用户 Steam 包的安装教程。先在下一台机器记录能力探测结果，再决定是否借用其 I/O 部分，并检查许可证和第三方依赖。

能力探测顺序：

1. 在 Steam 中确认 AppID、分支和 BuildID，记录实际启动程序与启动选项。
2. 依该 Build 的公开文档检查外部视觉控制、帧导出、姿态和反馈接口。响应成功必须有实际新帧/姿态或控制效果验证。
3. 检查图像、渲染时刻、相机姿态、分辨率、投影/FOV 是否来自同一帧，能否绑定重启后的流代次。
4. 先完成不射击的角度响应检查，再验证实际出膛/命中计数语义。
5. 若只能截图，先做检测回放。缺同帧姿态/投影时不把截图与异步遥测拼成合格 PnP/ROI 闭环；缺控制接口时记录为观测模式。

### 拓扑 A：Windows 同机功能验证

游戏与视觉进程在同一台 Windows 电脑，优先复用经版本核验的本地帧接口。需新增独立仿真 CMake 目标，隔离 SocketCAN、厂商相机 SDK、ROS2；不能把现有 Linux/macOS 构建命令当成 Windows 构建保证。

这一拓扑适合打通功能。若游戏与推理同时使用核显，必须记录渲染负载、游戏帧率及 CPU/GPU 竞争，不能把其结果当成视觉机独占硬件性能。

### 拓扑 B：Windows 游戏电脑 → 独立视觉机

用于进一步接近 i7-13620H 视觉部署。公开参考桥的本地共享内存不能跨电脑使用；需要新增 Windows 采集/控制中继与视觉机接收适配器，保持游戏本地控制通道的边界。首轮不预设网络协议端口或伪造已有中继。

一帧数据应原子封装图像及其元数据。1440×1080 BGR、100 fps 的未压缩图像负载约为 **466.6 MB/s、3.73 Gbit/s**，已超过千兆链路的理论线速。因此接入时必须按实际带宽选择分辨率/帧率/传输方式；若压缩，编码、传输、解码耗时与角点误差都纳入比较，并在 U/C/R 间锁定同样设置。

跨机原始 QPC/steady_clock 数值不能直接相减。没有已验证的时钟映射和误差界时，只报告同主机接收→指令发送耗时及往返测量；不报告伪造的单程端到端年龄。

## 5. 建议新增的适配边界（计划，尚无函数体/入口）

```text
Steam 帧接口 / Windows 中继
  → 原子帧包（图像、frame_id、姿态、投影、时刻、流代次）
  → 接收校验 / 时钟映射 / 最新帧邮箱
  → U 包装器 或 C/R FrameProcessor
  → 仿真指令适配器
  → 游戏反馈与独立评估记录
```

| 计划模块 | 责任与现有接口 | 接入验收 |
| --- | --- | --- |
| `io/simulation/frame_source` | 输出拥有图像数据的 `CapturedFrame` / `FrameContext` | SDK/共享内存释放后像素仍有效；帧和姿态不串配 |
| `io/simulation/clock_mapping` | 转成 `FrameTiming`、`AlignedPose`，保留原始时刻和映射依据 | 已知偏移/漂移/暂停/重启测试；未知误差不填零 |
| `io/simulation/command_sink` | 转换 `io::Command` 的单位、符号、坐标与控制/射击字段 | 单轴正负角度、禁控/清火、断线与重连测试 |
| `src/simulation_runner` | 不构造真实相机/CBoard；组装 YOLO、Solver、Tracker、Decider、Aimer、Shooter | U、C、R 分别使用独立状态；沿用原过滤和优先级 |
| C/R 异步执行器 | 拆分只读准备、任务提交、结果归属校验、串行正式提交 | 使用已有 `InferenceJob`；不能从 worker 写 Tracker |
| 场次记录与评估 | 帧、命令、反馈、资产和时间来源分别记录 | 真值只进入评估通道，不作为观测喂给 EKF |

计划名称用于文件所有权和实现交接，不代表这些类/目标已经存在。当前有效入口仍以 CMake 和源码为准。

### 帧与坐标契约

- 至少携带 schema/protocol 版本、stream_epoch/frame_id、图像宽高/像素格式/步长、原始渲染时间、接收时间、同帧相机姿态、投影/标定版本和来源身份。
- 原图为未画框的实际视口图像；记录 UI、抗锯齿、曝光/模糊设置并在对照中锁定。
- 游戏世界、相机、云台/枪口及工程坐标系逐一记录轴方向、左右手系、米/厘米、弧度/角度与四元数顺序。用已知轴向运动和重投影验证，不能只交换四元数分量猜映射。
- 相机投影只在确认其模型后由 FOV 等信息构造 K；不能照搬实体海康标定，也不能未经检查就设畸变为零。
- 重生、接管对象改变、分辨率/FOV/相机挂点改变、时间回退/重放定位和流重连均需更换 epoch 或标定代次、清理在途任务并重捕获。
- 游戏暂停/变速时，仿真时间用于运动模型，主机单调时间用于真实执行耗时。两种时钟映射必须显式；首轮先固定实时倍率并测试暂停恢复。

### 旧装甲资产契约

先核实游戏中的类别、大小、点序、三维物点、倾角、安装与装甲数量。上游 135/230 mm 宽、56 mm 灯条长度和 ±15° 是参考模型，不能仅凭游戏“看起来是旧板”认定完全一致。

优先锁定仓库的 YOLOv5 + 640 输入，与现有 sentry 分支保持一致；YOLO11 作为单独实验，不在 C/R 对照中换权重。后端当前输出布局为 v5 `[1,25200,22]`、v11 `[1,50,8400]`，解析器不互换。

几何可使用明确标注的旧装甲兼容实验资产（`allow_legacy_reference`、`legacy_compatibility_experiment` 和数据集键），或具有证据的仿真专属 confirmed 资产。几何键、权重身份、点义、类别映射和初始化规则必须一致；confirmed 只确认该仿真版本，不升级为实物标定。

本次核验的权重 SHA256 已放入场次模板。加载身份仍需与后端能力输出核对，填写同名字符串不构成模型兼容证据。几何缺失时允许检测采样，禁止伪 PnP/ROI 先验。

## 6. 首轮计算预算与开关

| 项 | 首轮策略 | 是否已接入 |
| --- | --- | --- |
| 主网络 | 每个处理帧最多一次，固定 640×640 | 同步 C/R 已有 |
| 全局搜索 | 替代该帧 ROI，不额外补第二次主推理 | 已有调度逻辑 |
| 输入等待区 | 只保留最新一个待处理帧，分别记录替换/过期/乱序 | C/R 邮箱已有；执行器待接 |
| 在执行请求 | 初始只用 1 个；2 个仅作为独立实验 | C/R 待接 |
| 推理准入 | 提交前检查年龄和预算，完成后再次检查截止时间 | U 当前主要是输出年龄门控；待补全 |
| 追加网络与 G4 | 局部定位、320 档、不确定性 ROI、校准 R、额外多摄推理均关闭 | 有部分条件实现，不用于本轮 |
| 采样 | 独立场次、开关和磁盘/内存/事件上限；测量采样开/关开销 | 有界采样已有 |
| 滤波器 | 正式状态仅在提交线程消费观测；控制查询只读副本 | C/R 已有事务约束 |

80 ms 年龄上限、40 ms 恢复、250 ms 全局搜索等 review 值都是讨论起点，不是目标设备标定。先用锁定场次测耗时、运动与重捕获，再预先登记 deadline、先验寿命、恢复与全局搜索间隔；缺依据时清单保持 null，不能被验收为通过。

现有 U 异步还需补行为验证：FIFO 不保证每次取到最新结果；满队列丢旧帧未调用统计回调会漏记 dropped；停止/异常/相机无帧时的阻塞退出也要测试。不能用编译通过代替这些验收。本轮方案未修复这些函数体。

### 模式配置差异（不是完整可启动配置）

U0 在自己的完整设备/仿真配置中显式关闭默认 U 异步，避免把同步/异步混成基线：

```yaml
pipeline:
  profile: upstream_reference
predictive_roi:
  enabled: false
async_inference:
  enabled: false
```

C0/R0 的共同完整配置须先补齐时间、几何、初始化、关联与控制依据；以下只表达唯一模式差异：

```yaml
pipeline:
  profile: corrected_baseline
predictive_roi:
  enabled: false  # C0；R0 只改成 true
uncertainty_roi:
  enabled: false
input_schedule:
  enabled: false
local_keypoint_model:
  enabled: false
measurement_noise:
  calibrated_noise_enabled: false
roi_samples:
  enabled: false
```

旧静态 `use_roi` 与新裁剪由真实后端统一处理，不能额外在仿真适配层裁一次图。首轮默认不追加局部网络；传统精修若启用，必须确认旧灯条与关键点语义并在 C/R 间保持一致。

### 首轮收益假设的量化方式

- ROI：1440×1080 原图中 20 px 宽装甲，全图缩至 640 后约 8.9 px；若有效裁取 480×480 再输入 640，网络中约 26.7 px。3 倍网络像素宽度不等于 3 倍精度，也不减少固定张量的主干计算。
- 异步：假设检测 10 ms、其余处理 3 ms且资源互不争用，周期可由 13 ms 接近 10 ms；相机若只有 60 fps，同一例子吞吐收益可能为零。该数值不是 i7 实测。
- 时序：假设存在未补偿 5 ms 偏差，视线角速度 1 rad/s，在 5 m 对应约 2.5 cm 横向误差。应验证补偿方向与残余误差，不能将时间对齐直接算成推理提速。

首轮没有可信的命中率百分点预期；各收益存在交互，不能相加或直接相乘。质量、年龄与实际命中产出以同场次实测为准。

## 7. 实验分组：分离 ROI、时序与异步收益

| ID | 路径 | 主输入 | 执行方式 | 用途 |
| --- | --- | --- | --- | --- |
| U-ref | 隔离的上游 bd9f5e7 参考构建 | 全图 640 | 同步 | 原版参考；需要同一仿真 I/O 边界 |
| U0 | 本项目 upstream_reference | 全图 640 | 同步 | 现有工程对照；未通过完整 U/C 行为回归前不宣称等同原版 |
| U1 | 本项目 upstream_reference | 全图 640 | 现有线程级异步 | U 异步运行验证，独立记录策略与队列 |
| C0 | corrected_baseline，ROI=false | 全图 640 | 同步 | 修正后的时间/关联/提交基线 |
| R0 | 与 C0 相同，ROI=true | 预测 ROI→640 | 同步 | C0/R0 只检验 ROI |
| C1 | 与 C0 相同 | 全图 640 | 新的有界异步 | C0/C1 检验执行器 |
| R1 | 与 R0 相同 | 预测 ROI→640 | 新的有界异步 | R0/R1 检验执行器及与 ROI 的交互 |

U-ref 与仿真桥需要适配；C1/R1 执行器尚未实现。原工作区的脏 `sp_vision_25`、M00 冻结 V4 夹具都不能冒充未修改的上游参考构建。参考源另行隔离检出，不覆盖现有工作区。

U/C 比较包含多项链路修复，不能将差异都归给时间对齐。时间收益另做离线已知延迟/姿态扰动实验，记录真实注入量，不伪造时间标定证据。C/R 必须锁定权重、几何、K/D、PnP、Q/R、过滤、控制、采样和输入尺寸；所有路径用独立 Tracker/调度器/Aimer/Shooter。

预设场景：大目标稳定跟踪、小目标远距离、左右转动、切板、目标入画边缘、遮挡/漏检、失锁重捕获、处理过载、流重连/重生。先固定底盘，首轮不同时验证平移补偿。每组使用相同种子/初始状态并至少重复 5 次；随机化或交错运行次序，保留逐次结果，不只取最好一轮。

## 8. 另一台机器的执行步骤

### 8.1 获取与锁定本次交接

```bash
git clone https://github.com/Muel-Cassini/sp_vision_advance.git
cd sp_vision_advance
git status --short --branch
git rev-parse HEAD
git switch -c codex/gestalt-round1-integration
python3 dev/predictive_roi/verify_handoff.py --fresh-restore
python3 -m json.tool docs/deployment/round1_session.template.json
```

以上是已有命令，不会启动游戏或机器人。接手后把已发布 commit 写进场次清单；不只写 `main`。原配置/实验清单写入忽略的 `configs/local/`、`records/round1/`，不要将本队原图或账户信息发布到仓库。

### 8.2 先验证算法依赖

macOS ARM64 只用于本机离线复核，按 [BUILD_AND_TEST](../BUILD_AND_TEST.md) 使用 `.deps`。i7/Windows/Linux 不能复制该环境。

Linux 算法测试需要 C++17、CMake/Ninja、OpenCV、Eigen、fmt、spdlog、yaml-cpp、nlohmann-json 和 OpenVINO 2024.6 C++ 开发/运行库。先确认实际 OpenVINO 安装前缀与 GPU 驱动：

```bash
python3 dev/predictive_roi/prepare_frozen_baseline.py
cmake -S tests/predictive_roi -B build/roi -G Ninja
cmake --build build/roi --parallel 4
ctest --test-dir build/roi --output-on-failure -j 4
```

这些 Linux 命令是既有入口，本次未在目标机执行。GPU 不可用时先以 CPU 做功能验证，性能报告必须保留实际 device，不能静默混比。Windows 需在新仿真目标中确认 OpenCV/OpenVINO/Eigen 等 ABI、编译器及 DLL 路径；Windows CMake/启动命令待适配代码存在且构建验证后写入，禁止直接运行虚构的 `gestalt.exe` 或 `simulation_runner`。

根整车工程硬编码 OpenVINO 部署路径并依赖硬件 I/O；它与独立算法测试工程是两种构建。后续实物 sentry 构建另外处理 ROS2/sp_msgs、厂商 SDK 和 CAN，首轮仿真不使用实物 I/O。

### 8.3 完成接口和资产检查

填好场次模板中的 null 项，核验帧原子性、坐标、投影、时钟、旧板几何与后端身份。先检测/重投影，再仅跟踪与角度控制，最后进入游戏射击评估。必须观察真实响应和反馈，不能仅以命令已发送判定接入成功。

### 8.4 按验收顺序运行

先通过 [R1-ENV 至 R1-SYNC](ROUND1_ACCEPTANCE.md)，再做 C0/R0 同步比较；异步执行器实现并通过所有来源/超时/退出检查后，才增加 C1/R1。每次只启用一个因素，按预先登记的预算和质量门槛决定保留/回退。真实硬件的满载性能复核放在仿真功能验证之后。

## 9. 日志与结果口径

至少记录：run/session、程序 commit、游戏 BuildID、桥版本、模型/几何/标定/参数哈希、设备/驱动、FrameKey、目标代次、图像/姿态来源、原始/映射/接收/推理开始结束/提交/发送时间、最后真实观测时刻、调度模式与原因、ROI/变换、主/局部/辅助推理次数、正式提交次数、各类丢帧、队列等待、阶段耗时与控制资格。

仿真另记录请求开火次数、实际出膛数、命中/伤害事件及其语义。不能把 fire=true 次数当作射弹数；伤害折算命中数需要先核实护甲/倍率/目标类型，无法判定时保持 null。精确召回与角点误差需要独立标注/渲染真值，预测角点不能给自己打分。

当前 `ValidationDomain` 只有 synthetic、recorded_video、target_hardware、vehicle。本交接 JSON 的 `sensor_domain: simulator` 不是现成运行时枚举；live 仿真接入须扩展合法报告域或使用独立仿真报告。录像回放按 recorded_video；合成输入按 synthetic。即使运行在 i7 目标机，也应额外声明图像来自游戏，不能填成真实海康/实车结果。

有同一时基依据时分别报告渲染帧→游戏控制效果、视觉接收→指令发送；跨机时单列传输/编解码与时钟误差。P50/P95/P99、最大值、样本数、过期比例、采样开销、满载温度/频率和游戏渲染 FPS 一起保存。没有独立证据的指标写 null。

## 10. 回退与停止条件

- R→C：仅关闭 `predictive_roi.enabled`；保留同一时间、几何、关联与控制修补。
- C1/R1→C0/R0：关闭计划中的 C/R 执行器，回同步；当前没有可用的 C/R async 开关，实施时需新增独立开关，不能误用只作用于 U 的 `async_inference`。
- U1→U0：`async_inference.enabled: false`。现有 queue_size=1 可供 U 调试，但仍不是完整的 C/R 帧绑定执行器。
- 无有效新帧、姿态/几何/映射/来源不可靠时拒绝对应更新或裁剪；预测存在不能刷新真实观测时间或恢复射击许可。
- 流/标定/接管身份变化时清理旧任务和状态，重新搜索。断开仿真外控时验证游戏实际交还控制，不能只退出视觉进程。
- 预算或质量不达标就记录该组失败，不通过增加过期阈值、关闭门控或换权重掩盖。

## 11. 当前交付状态与后续实现顺序

本次完成部署方案、实验矩阵、模板、交接指令和文档一致性修订；没有新增游戏桥、仿真可执行程序或 C/R 异步函数体。实际复核与发布记录见 [2026-12-10](../validation/2026-12-10.md)。

实现顺序：Steam 版本与能力核验 → 无硬件依赖仿真入口/同帧适配 → 旧板几何与时间资产 → U0/C0/R0 同步闭环 → 修正异步统计/退出与准入 → C/R 有界执行器 → C1/R1 对照 → i7 满载预算搜索。MPC/联合选板、自车平移及小输入另开实验。

## 来源

- [同济锁定基线](https://github.com/TongjiSuperPower/sp_vision_25/tree/bd9f5e798fa3c6dd3b483ae6627796afb41c608d)
- [Steam《格式塔系统》](https://store.steampowered.com/app/4007690/?l=schinese)：身份线索；用户安装 BuildID 仍待核对。
- [候选桥接口文档](https://github.com/ChangeClock/sp_vision_25_gestalt_system_bridge/blob/1a413be151c9fa26266884035cde955a484e2388/docs/ai-cookbook-command-guide.md)：第三方参考，未在用户 Steam 包验证。
- [OpenVINO 低延迟优化](https://docs.openvino.ai/2024/openvino-workflow/running-inference/optimize-inference/optimizing-latency.html)：并发和多模型可能增加延迟，具体设备实测。
