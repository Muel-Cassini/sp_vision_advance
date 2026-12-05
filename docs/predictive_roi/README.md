# 自瞄框架 V4：完整声明、唯一提交与有条件扩展

当前已实现并集成核心 C/R 链和默认关闭的 G4 软件门控。2026-12-05 中央验收为 130 Passed、1 Skipped；完整 U/C 场次回归、真实扩展模型/标定和目标平台验证仍未完成。
当前状态与可复现命令见 [集成复核](../../deliverables/predictive_roi/integration/INTEGRATION_CHECK.md)。下文保留 V4 设计与历史交接背景，具体实现以当前源码和复核记录为准。
[VALIDATION.md](VALIDATION.md) 是 SOURCE_SNAPSHOT 引用的冻结历史文档（原内容与哈希必须保留），不能单独作为当前结论；当前验收状态以本页顶部集成复核为准。

整体调用关系、每个函数职责与阶段出口见 [FRAMEWORK_V4.md](FRAMEWORK_V4.md)。
本轮变更记录：[CHANGES_2026-12-01_V4_FRAMEWORK.md](CHANGES_2026-12-01_V4_FRAMEWORK.md)。
后续实现任务已整理为 [分模块提示词包](implementation_prompts/README.md)；
该交接资料的修改记录见 [2026-12-02记录](CHANGES_2026-12-02_IMPLEMENTATION_PROMPTS.md)，未开始算法实现。
此前 [V3](CHANGES_2026-12-01_V3_DOT_MATRIX.md) / [V2](CHANGES_2026-12-01_V2.md) 保留为历史记录。

当前决定：PnP 位姿观测 → 关联/门控 → EKF → 原控制分支仍是主链路。
新屏外框、点位、常亮标记、尺寸、安装倾角和刷新方式均未确认，不写入猜测常数。
PnP 不依赖灯条，但依赖真实二维点与已知三维点的对应关系；ROI 不依赖像素域 EKF。
未知几何可全图检测/采样，不能因此初始化三维跟踪或授予预测裁剪资格。

## 仓库与证据边界

独立克隆自 TongjiSuperPower/sp_vision_25 的当前 main，基线为
`bd9f5e798fa3c6dd3b483ae6627796afb41c608d`，开发分支 `codex/predictive-roi-framework`。
未重置父工作区、未提交或推送；不是已核实的本队部署版本。仓库内无适用 AGENTS.md。

原同步入口 [src/sentry.cpp](../../src/sentry.cpp)：取帧 → imu_at(timestamp-1ms)
→ 设置 Solver 姿态 → YOLO → Decider → Tracker 内 PnP/预测/更新 → Aimer/全向决策 → Shooter/发送。
公开哨兵配置选 v5/OpenVINO/GPU，use_roi=false；v5/v11 都固定 640×640。
SDK 返回后和 CAN 回调中的主机时间戳不是已证实的曝光/采样时间。

## 依赖顺序

```mermaid
flowchart TD
    A[几何资产确认或明确限定的旧模型实验] --> G0
    A --> G2
    A --> G3
    G0[G0 原链路修复和数值契约] --> G2[G2 合法观测、整帧关联与提交]
    G1[G1 时间对齐、帧资格与新鲜度] --> G2
    G0 --> C[C 修正后全图基线]
    G1 --> C
    G2 --> C
    C --> G3[G3 固定输入预测 ROI]
    G3 --> G4[G4 条件具备后再评估独立实验]
```

完整前置条件、阶段出口与故障处理见 [DEPENDENCIES.md](DEPENDENCIES.md)。
这里的 G0–G4 是验证阶段，不是已通过的资格或运行开关。

## U/C/R 三条实验路径

| 路径 | profile / ROI | 预期行为 |
| --- | --- | --- |
| U 原始参考 | upstream_reference / false | 原 detect/track/Aimer，不调用新声明；已知缺陷保留为历史参考 |
| C 修正后基线 | corrected_baseline / false | 修复、时间资格、合法 PnP、关联/门控/提交全部启用，固定输入全图 |
| R 预测 ROI | corrected_baseline / true | 与 C 共用完整观测链，只改变检测视图 |
| 非法组合 | upstream_reference / true | 启动验证拒绝，不能把新裁剪挂到未修复先验上 |

**ROI=false 不再等价于退回旧滤波。** 回 U 必须另选 profile；C↔R 只切 ROI。
比较 ROI 收益使用 C 对 R；U 对 C 报告原链路修复/时间/关联的整体差异，不混算。

## 模块与预期函数

下表为原 V4 契约清单；当前对应实现已经进入中央构建。

| 模块 | 关键接口 | 职责和状态边界 |
| --- | --- | --- |
| core/frame.hpp | FrameKey / FrameEligibility | epoch+frame_id 绑定；检测、更新、预测裁剪三种许可独立 |
| core/geometry.hpp | GeometryContext / evaluate_geometry_readiness | 未确认/旧参考/已确认几何分开；物理点与 ROI 支撑区域分开；同一刚体和资产版本 |
| core/estimate.hpp | KinematicState / propagate_estimate / enumerate_model_armors | 固定 11 维值快照；具名角速度/半径；正式预测和查询同源 |
| core/time_alignment.hpp | make_frame_timing / make_imu_query / make_aligned_pose / evaluate_frame | 原始时间、偏移符号和证据保留；坏姿态不能靠全图恢复更新许可 |
| io/frame_delivery.hpp | LatestFrameMailbox | 相机保留最新待处理帧，拥有图像数据，有界等待 |
| io/pose_history.hpp | ImuHistory | 非消费式时间历史；不同于相机 latest 策略 |
| CBoard | imu_at_with_metadata | corrected 查询用历史、截止时间；PnP/ROI 同一次查询 |
| core/transaction.hpp / Target | CommitCursor / CommitReceipt / 私有提交方法 | 初始化/更新/预测/重置互斥；拒绝同帧重复提交和旧revision；账本不存第二套x/P |
| Aimer | evaluate_rotation_regime | 具名角速度，正负高速对称，不读取半径作速度 |
| observation/types.hpp | ObservationDefinition / ClassEvidence / ImageFeaturePoint / PoseHypothesis | 原始四点载荷不代表新屏角点；保留物理点 ID、权重/语义和位姿候选 |
| observation/association.hpp | build_observation_batch | 按 observation_id 连接最终角点与类别证据，不能按过滤后列表位置猜 |
| observation/association.hpp | resolve_geometry | 按权重、类别映射、点定义选择几何；未知新屏不套旧尺寸 |
| Solver | solve_observations_checked / legacy_reference_geometry | 合法几何后才求 PnP；旧常数只抽为明确标记的参考资产 |
| observation/association.hpp | evaluate_prior_innovation / associate_frame | 同一先验上的整帧一对一关联，更新前 NIS；不改正式状态 |
| observation/association.hpp | select_initial_observation | 无 prior 时使用真实检测和合法几何初始化，不做伪创新检验 |
| observation/initialization.hpp | make_initial_estimate | 合法PnP和显式模型/半径/P0生成初值；初始化只消费一次 |
| observation/association.hpp | apply_accepted_observations | 纯候选后验；无提交/续期副作用，仅正式提交内部调用一次 |
| Tracker | estimator_snapshot / track_frame | 直接返回TrackingFrameResult，撤下上一帧反馈缓存接口 |
| roi/snapshot.hpp | predict_to_frame | 只读资格检查后复用 propagate_estimate，不复制 Target |
| roi/predictor.hpp | project_candidate_armors / build_roi_bounds | G3 包围各候选的固定支撑区域；不以动态图案亮斑作为几何 |
| roi/scheduler.hpp | choose_detection_plan / update_scheduler | U/C/R 分派；持续时间恢复；周期全图替代本帧 ROI |
| roi/transform.hpp | make_frame_transform / restore_to_original | 真实 sx/sy/padding，网络/原图类型分离，一次恢复全部几何 |
| YOLO/v5/v11 | detect_frame / infer_and_decode_frame / finish_frame_armors | 固定输入和真实分支解析；显式 detector_only/legacy_lightbar，后者需旧特征资格 |
| roi/network.hpp | PreparedNetworkInput / InferenceJob | 同步输入有所有权；仅声明后续异步所有权契约，不接旧异步代码 |
| roi/debug.hpp | draw_overlay / serialize_record / SampleCollector | 分阶段耗时、年龄、拒绝原因、版本和有上限采样 |
| runtime/frame_processor.hpp、control.hpp | FrameProcessor::process / finalize_frame_feedback / evaluate_control_input | 唯一编排、本帧反馈、跳过帧/控制资格；不自动发CAN/ROS |
| roi/uncertainty.hpp、resolution.hpp | assess_projection_uncertainty / PreparedModelPool / choose_roi_and_input | G4声明：保守误差边界和预热档位池，缺资产不启用 |
| observation/quality.hpp | make_quality_record / choose_measurement_noise | 默认原R；独立标定具备后才选校准噪声 |
| data/session.hpp、evaluation/replay.hpp | validate_session_split / ReplayRunner | 场次划分、未标注采样、独立实例与指标证据范围 |

V1 的 target_copy、snapshot_for_roi、last_roi_feedback 接口已撤下；不是保留两套并行状态。
core::EstimateSnapshot 只有一套固定维 x/P 与模型规则，不携带 Target/诊断容器。
正式 EKF 仍由 Target/Tracker 拥有；快照是独立值，查询不能写回。

## corrected 路径每帧调用约定

```text
相机最新帧 + 原始时间/epoch/frame_id
→ 有证据的时基映射、非消费式 IMU 包围查询
→ evaluate_frame：分别给出检测/状态更新/预测裁剪资格
→ prepare_frame：C 全图；R 在可信先验上生成 ROI，否则全图
→ detect_prepared_frame：最多一次主相机推理
→ 真实原图坐标、稳定 observation_id、权重/点定义、类别/点质量记录
→ 保留 Decider 业务过滤和优先级
→ 若允许状态更新：一次 track_frame
   → 连接观测 → 解析已确认几何 → PnP 候选 → 一次纯运动预测 → 同先验联合关联/门控
   → 候选数值更新 → 一次正式提交 / 合法空观测漏检
→ finalize_frame_feedback构造本帧反馈；不调用Tracker也有当前帧零提交结果
→ 控制资格检查和原控制分支；最后约束发射许可
→ 调度、年龄/耗时日志、受限场次采样
```

PnP 候选生成与纯预测在计算上可交换先后；关联必须等到两者齐备，并只使用同一个先验。
已有目标的有效跟踪帧正式运动预测恰一次；首次初始化可以为零次。
多条合法匹配可以更新，但不能多次调用 Tracker 或把多解当多条独立观测。
新路径不叠加调用旧track/update_target；Target私有提交方法只由Tracker调用。
初始化不能同帧再更新同源观测；CandidateUpdateResult不是CommitReceipt。

有效时刻/姿态下无检测：空观测进入正常漏检处理。姿态无效：可以全图检测和记录，
**不做该帧 PnP/EKF 测量更新**，不拿旧姿态顶替；空/乱序/重复图像不额外推进状态机。
预测查询和纯预测不刷新 last_accepted_observation_time。

几何资格是时间资格之外的另一道条件：可靠姿态不代表点阵物点已知。
几何未确认时该检测无 PnP 候选/测量更新；旧先验不兼容时清理并全图等待合法重捕获。
没有先验则保持未初始化；全图搜索不能补出未知尺寸。缺 ROI 支撑区域但 PnP 几何完整时，
可保留合法 PnP 跟踪并使用全图。资产改变必须校验/换代次，不能沿用旧定义初始化的状态。

## ROI 和后续研究边界

G3 仍固定输入，联合包围模型候选的支撑区域，保守恢复；不承诺加速或概率覆盖。
像素域角点更新已暂缓：不提供本轮开关/接入，不是 G3 前置依赖，也不替换 PnP。
可见候选筛选、时间误差包络、独立局部关键点模型、320/640 调度仍属于有条件的 G4。
没有兼容资产或标定数据不提供假开关。原 R 先保留；修正的是 NIS 定义、观测接受与数值安全。
完整自车平移、新装甲类别/物点/安装几何均未确认。

专项解释：[检测、定位、识别分别评估](DETECTION_LOCALIZATION_IDENTITY.md)、[PnP 渐进重构](PNP_REFACTOR.md)。

## 检查与下一轮审阅

```bash
python3 dev/dependencies/run.py cmake -S tests/predictive_roi -B build/roi-framework-v4 -G Ninja
python3 dev/dependencies/run.py cmake --build build/roi-framework-v4 --target roi_framework_headers --parallel 2
python3 dev/dependencies/run.py ctest --test-dir build/roi-framework-v4 --output-on-failure
```

当前请先执行 `cmake --build build/current-review` 再运行 CTest；原命令保留作历史接口检查。
详见 [TEST_PLAN.md](TEST_PLAN.md) 和 [VALIDATION.md](VALIDATION.md)（后者为冻结历史记录，不是当前结果）。

先检查：三种许可是否合理、C↔R 的隔离是否完整、一对一关联/提交续期是否一致、
PnP 是否保留主链路、几何/灯条修正是否正确设限、PnP 先验是否重复使用、
ROI 是否独立于像素域滤波。当前验收状态以顶部的集成复核记录为准。
