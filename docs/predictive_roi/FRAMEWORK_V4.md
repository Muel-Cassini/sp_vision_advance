# V4 整体框架：PnP 主链路、预测 ROI 与有条件扩展

## 状态和使用范围

本文件是函数框架审阅稿。所有新增算法、加载、编排、推理池、采样与回放函数均仅声明，
没有函数体，没有接入 src/sentry.cpp。结构体默认值不代表算法已经执行。
头文件可编译不等于可链接调用，更不等于 PnP/ROI/点阵屏/实车验证通过。

公开仓库基线仍为 bd9f5e798fa3c6dd3b483ae6627796afb41c608d，分支 codex/predictive-roi-framework。
用户原有修改保留，原算法.cpp、入口、模型、标定和根CMake不改，不提交或推送。
新屏结构/固定标记/点位/尺寸/安装/刷新未知；只用兼容旧数据或明确标为虚构的合成夹具验证契约。

## 整体模块和依赖

```mermaid
flowchart TD
    IO[最新帧 / IMU历史] --> F[时基映射与FrameKey资格]
    A[权重 / 点义 / 几何资产] --> P[只读ROI规划]
    F --> P
    S[上一轮已提交状态] --> P
    P --> D[一次主相机检测 / 一次原图恢复]
    D --> B[原Decider过滤与优先级]
    B --> G[真实点与几何匹配 / PnP候选]
    A --> G
    S --> T[一次正式跟踪先验]
    G --> M[同先验关联 / 更新前门控]
    T --> M
    M --> C[初始化或候选更新 / 唯一正式提交]
    C --> O[本帧反馈 / 控制资格 / 原Aimer与Shooter]
    O --> L[日志 / 有界原图采样 / 回放评估]
    C --> N[下一帧快照来源]
```

像素域 EKF/MAP 继续暂缓，无本轮声明或开关。预测 ROI 只依赖合法整车状态与几何投影，
无需替换 PnP 后端。G4 边界/输入档位/噪声是独立消融，不混算收益。

| 层 | 文件 | 主要职责 |
| --- | --- | --- |
| 帧与时间 | core/frame.hpp、time_alignment.hpp、io/frame_delivery.hpp、io/pose_history.hpp | 帧身份、时间语义、最新图像、非消费式姿态历史、有界查询 |
| 几何与状态 | core/geometry.hpp、estimate.hpp | 物理对应/资产版本、唯一11维值快照、纯运动原语、实际模型候选 |
| 事务 | core/transaction.hpp | 帧/代次/revision检查、提交账本和真实消费回执 |
| 观测与初始化 | observation/types.hpp、association.hpp、initialization.hpp、solver.hpp | 真实点、PnP多解、初始化规则、关联/门控、候选后验 |
| 固定输入ROI | roi/snapshot.hpp、predictor.hpp、scheduler.hpp、transform.hpp、network.hpp | 只读查询、候选支撑投影、回退、裁剪/补边、坐标恢复 |
| 运行编排 | runtime/frame_processor.hpp、tracking_result.hpp、control.hpp | 单帧入口、当前帧反馈、唯一事务、控制边界 |
| 有条件扩展 | roi/uncertainty.hpp、resolution.hpp、observation/quality.hpp、localizer.hpp | 保守/校准边界、预热档位池、质量/R及有额外预算的局部定位 |
| 数据和实验 | data/session.hpp、evaluation/replay.hpp、roi/debug.hpp | 原图事件采样、场次划分、独立回放与证据分域 |

## 每帧具体调用约定

### 1. 接收与时间资格

LatestFrameMailbox交付独立拥有图像的CapturedFrame；处理跟不上只替换未消费图像。
ImuHistory保留有界历史，不因相机丢帧或重复查询消费样本。
make_frame_timing → make_imu_query → make_aligned_pose → make_frame_context → evaluate_frame。

FrameKey=(stream_epoch,frame_id)。原始时间、图像参考时间、偏移和证据均保留。
原SDK返回/CAN回调时间不自动变成曝光/采样时间；不把旧-1ms或发弹延时当标定。
检测/状态更新/预测裁剪时间许可独立，几何许可另检查。

### 2. 冻结配置并规划检测视图

load_runtime_config将所有审阅节点装入拥有自身数据的不可变RuntimeConfig。
FrameRequest持有该版本直到检测、提交、控制和记录完成；不中途读取新全局配置。
FrameProcessor::process是corrected路径唯一逐帧编排入口。

prepare_frame从Tracker::estimator_snapshot取得值快照，再经predict_to_frame检查时间、
真实观测年龄、代次、标定与几何目录。查询不写状态、不续期，也不调用有副作用的convergened()。
propagate_estimate与正式跟踪共用方程；预测到本帧图像时刻，不是未来命中时刻。

enumerate_candidate_armors按2/3/4等已确认模型枚举；project_candidate_armors投影固定支撑点，
build_roi_bounds联合包围、扩张和裁边。无效/过大/过期/失锁或周期搜索选择全图。
全图替代该帧ROI，不能在ROI漏检后再追加第二次推理。

### 3. 一次检测和一次坐标恢复

detect_prepared_frame → prepare_network_input → 对应真实YOLO分支解码 → restore_to_original
→ finish_frame_armors/finish_decoded_frame。

G3固定640×640，动态裁剪与原use_roi统一管理；FrameTransform记录实际sx/sy、padding、
原图尺寸、裁剪范围和帧键。PnP用恢复后的原图点及原图K/D，不叠加旧offset。
detector_only仅保留真实定位输出；legacy_lightbar必须与旧点义、后端能力和已知旧数据兼容。
检测框、动态亮斑包围框和预测点不冒充物理点。

### 4. 原业务过滤和几何解析

保留Decider的敌我/无敌状态/过滤/优先级；外部ROS业务状态由调用者按原规则提供。
build_observation_batch按observation_id连接最终原图点和证据，不按过滤后列表位置猜。
resolve_geometry绑定权重、类别映射、关键点定义、物理点ID、刚体坐标和安装模型。

| 条件 | 处理 |
| --- | --- |
| 当前目标物点/安装未知且无兼容先验 | 全图检测/采样，不生成PnP、不初始化/不置found |
| PnP及安装模型完整，仅ROI支撑区域缺失 | 全图；合法PnP/关联/提交继续，成功真实观测正常续期 |
| 另一条候选检测几何未知 | 仅拒绝这条候选，不清空仍合法的已跟踪目标 |
| prior自身几何/标定/安装模型不兼容 | 查询立即撤销使用许可；正式处理清理或以合法PnP重新初始化 |

坏姿态/跳过帧若不调用Tracker，不能因尚未物理清理旧状态继续输出目标：本帧控制资格先行阻断，
后续合法正式事务再完成清理。只读查询始终不负责改Tracker。

### 5. PnP与首次初始化

Solver::solve_observations_checked检查成功、有限值、正深度、重投影和多解。
同一observation_id的候选解是备选解释，最多一个进入测量贡献。
原兼容分支的yaw精化规则保持一致；未知新屏不继承旧倾角假设。

首次发现走select_initial_observation → make_initial_estimate。
InitialModelRule必须提供已确认模型、装甲数、初始半径、P0和证据；未知不靠旧常数补齐。
候选包含帧/标定/几何/新代次及已消费观测ID，再由Target的初始化事务正式写入。
无prior不伪造NIS；初始化消费真实观测一次，该帧不能再做同源测量更新。

### 6. 已有目标的关联和更新

Tracker::track_frame内部从上轮正式状态构造本帧先验一次，不叠加调用整段旧track/update_target。
ROI查询可以另算同一纯预测，但不推进正式状态。例如state=1000ms、image=1016ms，
查询和正式处理都从原状态预测16ms；不能把查询结果写回后再预测16ms。
last_accepted=984ms时观测年龄仍为32ms，不因预测变成16ms或0。

所有候选在同一prior上关联/门控，实际R选择同时用于门控和后验计算。
apply_accepted_observations返回CandidateUpdateResult，只有候选后验和已应用ID，不是提交回执。
Target::commit_associated_frame内部唯一调用它一次；外层不得先算后再让提交重复更新。
多个合法装甲可各贡献一次；运动预测和正式提交不随观测数量增加。

### 7. 唯一正式写回与账本

Target新增的corrected提交方法私有，仅friend Tracker可调用。每帧互斥选择：
初始化、测量、预测先验或重置；不是每种都提交一遍。
FrameCommitContext绑定FrameKey、图像时刻、预期generation/revision、标定和几何目录。
validate_commit_context/validate_commit_candidate拒绝重复帧、旧事务、错时刻/资产及非法数值。
写x/P、模型、时刻、CommitLedger和真实观测年龄作为一个事务完成；任何失败不能部分写回。

CommitReceipt只在正式写回后报告state_written及consumed_observation_ids。
只有初始化或真实测量成功消费观测才续期；预测先验、拒绝、仅关联成功、纯候选计算都不续期。
Target账本维护唯一来源元数据，Tracker不另维护一份相互可能分叉的观测时间/标定缓存。
新代次由Tracker分配；state_revision每次正式提交递增，ROI/Aimer查询不改变。

### 8. 本帧结果、控制与下一帧

track_frame直接返回TrackingFrameResult；撤下last_frame_feedback，防止取到上一帧缓存。
其中estimate由提交后的正式快照导出，不能转发尚未更新revision的候选后验。
finalize_frame_feedback用本帧输入和可选跟踪结果合成反馈；make_skipped_frame_result处理不调用Tracker的帧。
反馈区分检测数、关联数、消费数、主/辅助推理数、跟踪/预测/初始化/提交/重置次数。

evaluate_control_input检查本帧身份、状态时刻、代次/资产、时间许可和真实观测年龄。
短漏检预测输出只按明确ControlPolicy许可，不当作新测量；坏姿态/失效资产不靠旧tracking字符串放行。
evaluate_and_gate_control使用目标副本调用原Aimer/Shooter，最终在Shooter之后约束许可。
FrameProcessor不发送CAN/ROS；原入口后续显式接入才发送命令。全向辅助相机预算另记。
Aimer未来命中预测不写Tracker，也不成为当前图像ROI来源。

## 有条件扩展的具体接口

### A. 不确定性边界

assess_projection_uncertainty将状态P及可取得的姿态/时间误差传播到像素支撑点。
expand_uncertain_bounds保留模型偏差下限及切换/漏检恢复；非法或过大仍回全图。
ProjectionErrorBudget缺项保持空，不填零。无联合误差模型时仅conservative_envelope，
probability_coverage_supported=false；小P不代表新外观识别可靠。

### B. ROI与输入档位

PreparedModelPool::prepare只在启动时加载/编译/预热；记录真实输入/输出张量和解码验证。
estimate_projected_feature_scale使用本帧预测几何；choose_roi_and_input结合ROI、预测特征像素、
有时效/代次约束的历史定位质量以及保持时间/滞回选择档位。
禁止使用本帧检测后才取得的质量决定本帧输入，避免因果循环。

ROI扩张后重新检查小目标/关键点网络像素；输入tensor与输出解析须实际兼容，不只改变resize。
推理只选择已有实例，逐帧禁止reshape/compile。缺兼容320等资产时功能保持关闭。
模型池结果通过YOLO::finish_decoded_frame复用恢复和分支后处理，保留原虚函数表。
同权重语义标识也须有资产证据，不能仅靠填相同字符串证明不同导出模型等价。

### C. 质量记录与R

make_quality_record记录输入尺寸、实际变换、权重/物点定义和定位质量。
choose_measurement_noise默认沿用legacy_geometry_R；无独立误差标定只记录，不用confidence当方差。
启用校准仍需权重/点义/尺寸匹配、独立数据和退化检查；最终R由关联门控与候选更新共同使用。
该决策从track_frame返回，供日志记录，不隐藏一次噪声更换。

PreparedKeypointLocalizer是另一项G4备选：全局发现后在原图局部定位，需兼容模型、真实点定义、
实际张量映射和预热。额外推理有独立预算/localizer_inference_count，G3必须为0。
输出保留ID并使用自身点义/定位权重，几何解析必须重新核对；不能沿用旧灯条标签解释新输出。
与传统灯条修正不隐式叠加，缺资产保持关闭，不声称训练已完成。

### D. 新屏困难样本与数据划分

SampleCollector按SessionMetadata采集原图、变换、低分/冲突/拒绝/漏检/失锁前后事件。
磁盘字节、事件数、内存字节与帧数均有上限，溢出统计丢帧/事件；禁用不写盘。
采集默认unannotated；预测和高分输出均不是标签。先按独立拍摄场次分split，再产生全图与扰动ROI。
validate_session_split检查原图/相邻帧/派生裁剪不跨集，人工独立标注另记录来源。

### E. 异步与回放

异步仍无执行器实现；InferenceJob拥有原图、输入、变换、配置、几何、variant和截止时间。
validate_async_result_binding拒绝过期/错流/错资产结果，旧结果只使用自己的变换。

ReplayRunner每条实验路径创建独立Tracker/调度/控制历史；validate_comparison锁定C/R公共条件。
软件合成、录像、目标硬件、实车分域报告。无独立标签不填写准确率/真实ROI覆盖率；
无目标硬件测量不填写硬件P95/P99和切档峰值，字段保持nullopt。

## 阶段出口、资产和测试

| 阶段 | 必要条件 | 出口证据 |
| --- | --- | --- |
| G0/G1/G2 → C | 原链路修复、数值/时间契约、兼容几何和初始化规则 | 初始化/多解/关联/唯一提交/拒绝不续期及帧资格测试 |
| C → R/G3 | C通过，固定搜索支撑区域和真实帧姿态 | 坐标逆变换、查询无写回、候选切换/失锁/全图恢复、单次预算 |
| A边界 | 状态P、可取得误差与模型偏差依据 | 独立投影雅可比、缺误差不填零、保守恢复；无概率夸大 |
| B档位 | 实际兼容模型/解码、预编译预热、像素与成本依据 | 张量/解析、联合像素条件、滞回/保持和硬件切档测量 |
| C噪声 | 独立定位误差数据 | 原R回归、资产匹配和退化处理；无数据仅记录 |
| 数据/实验 | 原图/姿态记录、场次来源；指标所需独立标签/设备 | split隔离、采样上限、回放独立实例和指标证据范围 |

53项行为规格与声明/CTest注册同名，全部待实现并跳过，见 [TEST_PLAN.md](TEST_PLAN.md)。
当前可执行检查仅为头文件/签名/依赖编译和文档/改动保护；本机结果见 [VALIDATION.md](VALIDATION.md)。
配置示例见 [predictive_roi.review.yaml](../../configs/predictive_roi.review.yaml)，所有新开关尚无运行效果。
