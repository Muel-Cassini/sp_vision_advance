# 2026-12-01 V4 修改记录：整套方案的声明框架

## 请求与交付边界

本次按“把整个改进方案的具体框架搭好，暂不实现函数内部代码”执行。
保留PnP主链路和新屏结构未知的前提，补齐V3逐帧审阅发现的缺口，并为后续耦合阶段建立接口。
新增函数、构造/析构、模型池、编排、采样和回放全部只有声明；没有空壳算法体或运行接入。
原.cpp、入口、权重、原标定、根构建不变；此前用户修改保留，没有提交或推送。

完整逐帧调用关系、模块和阶段出口见 [FRAMEWORK_V4.md](FRAMEWORK_V4.md)。

## 本次核心调整

| V3状态/问题 | V4框架 |
| --- | --- |
| 初始化从PnP到11维初值的责任不明确 | InitialModelRule与make_initial_estimate明确模型/半径/P0/来源，初始化消费一次真实观测 |
| 候选更新结果也叫committed count | CandidateUpdateResult只表示候选；CommitReceipt才报告正式写入和实际消费 |
| 外层可能先apply再commit重复更新 | Target提交方法私有，仅Tracker调用；更新事务内部唯一一次apply |
| 同帧/过期提交缺少明确账本契约 | CommitCursor、FrameCommitContext、CommitLedger：帧、代次、revision、时刻和资产校验 |
| last_frame_feedback可能读到旧帧 | 撤下此声明，track_frame直接返回TrackingFrameResult |
| 跳过Tracker的帧缺反馈/控制边界 | finalize_frame_feedback、make_skipped_frame_result、ControlInput/Eligibility绑定本帧 |
| 未知几何与仅缺支撑区域的验收冲突 | 拆开：前者拒绝PnP，后者全图PnP成功后仍可续期 |
| G4只有研究条目 | 补边界、模型池、档位调度、质量/R、局部定位、场次数据与回放的声明和资产门槛 |

## 新增文件及职责

| 文件 | 关键声明 |
| --- | --- |
| core/transaction.hpp | CommitCursor/Context/Ledger/Receipt、validate_commit_context/candidate |
| observation/initialization.hpp | InitialModelRule、make_initial_estimate、配置检查 |
| runtime/tracking_result.hpp | 当前帧TrackingFrameResult、独立目标副本、提交后快照 |
| runtime/control.hpp | evaluate_control_input、evaluate_and_gate_control |
| runtime/frame_processor.hpp | 不可变RuntimeConfig/FrameRequest、FrameProcessor::process、跳过帧与反馈构建 |
| roi/uncertainty.hpp | 误差预算、投影不确定性、保守边界扩展 |
| roi/resolution.hpp | PreparedModelPool、实际张量/解码证据、特征尺度与ROI/输入联合调度 |
| observation/quality.hpp | 质量记录、独立标定资产、默认原R和有条件噪声选择 |
| observation/localizer.hpp | 有额外预算和资产检查的PreparedKeypointLocalizer |
| data/session.hpp | 原图/派生ROI清单、未标注状态、按拍摄场次划分 |
| evaluation/replay.hpp | 独立实例ReplayRunner、对照条件与证据分域报告 |
| docs/predictive_roi/FRAMEWORK_V4.md | 整体依赖、逐帧顺序、写回责任、未知几何分支及G4出口 |

同步更新原头文件：estimate、observation types/association、Target、Tracker、YOLO/v5/v11、
roi配置/计划/检测帧/编排/网络任务/日志，以及独立编译和行为测试声明/注册。
新增类使用PImpl所有权声明；没有实现文件，不能据头文件编译宣称可链接或运行。

## 一帧的处理约定

1. 映射图像时刻、非消费式查询IMU，建立FrameKey/FrameContext和三类时间许可。
2. FrameProcessor持有一个不可变配置版本，查询上一轮值快照，预测到本帧；无副作用。
3. 按候选固定支撑区域规划ROI或全图。G3固定输入，周期全图替代ROI，总主检测预算一次。
4. 一次裁剪/缩放/补边/推理和一次原图恢复，保留点义/权重/ID。原业务过滤和优先级保留。
5. 解析几何；未知目标只检测/采样，未知的另一候选不清空合法目标。缺ROI支撑仍可合法PnP。
6. 合法PnP候选后，首次初始化或已有目标关联/门控；不把多解当独立观测，不调用整段旧track叠加。
7. 每帧互斥进行初始化/测量/预测先验/重置事务，正式写入最多一次；重复帧和旧revision拒绝。
8. 当前帧反馈和控制资格独立构造。真实提交才续期；Aimer预测副本，最终发射许可再次约束。
9. 日志/有界场次采样，提交后状态供下一帧查询。FrameProcessor本身不发送CAN/ROS。

ROI纯查询可重复计算，不等于重复推进状态。初值或候选后验都不是提交回执。
新路径的Target来源元数据由账本维护，Tracker不再另存一份可能分叉的观测时间/标定缓存。
坏姿态/跳过帧若没调用Tracker，本帧仍撤销失效目标的使用许可；正式清理可在后续合法事务完成。

## 后续阶段及缺失条件

- 不确定性边界默认关闭。缺姿态/时间误差不填零；无联合误差模型仅保守包络，不承诺概率覆盖。
- 输入档位默认关闭。缺兼容320等资产/实际张量解码/编译预热证据，不能启用；逐帧禁止reshape/compile。
- 定位质量默认只记录，沿用原几何R；无独立定位误差标签不以confidence构造方差。
- 局部定位模型默认关闭，缺训练资产/真实点义/张量映射/预热及额外预算不启用，额外推理单列。
- 采样默认关闭，磁盘/事件/内存/帧数都有上限；默认unannotated，场次先划分再裁剪/增强。
- 异步只有任务/结果所有权和绑定验证声明，没有执行器；旧结果使用自己的变换和资产。
- 回放/硬件/实车尚未运行；没有标签不报告准确率/真实覆盖率，没有目标设备不报告硬件P95/P99。
- 像素域EKF/MAP继续暂缓，没有实现声明/开关，不是预测ROI前置依赖。

## 配置与兼容性

更新 [predictive_roi.review.yaml](../../configs/predictive_roi.review.yaml)：增加初始化、控制、
不确定性、输入档位、噪声、局部定位、场次和采样缓存节点。所有解析函数仍只有声明。
未知新屏几何目录和初始化规则保持空；未填写任何新屏尺寸、点位、半径或安装常数。
U保持旧路径参考，C/R使用同一PnP、几何、定位、时间、Q/R、关联和控制策略，只改变检测视图。
新增非虚方法/友元声明，不修改原YOLOBase虚函数表；既有YOLOBase缺虚析构警告保留。

## 验收规格与真实执行结果

行为规格由32扩展为53，新增21项；声明/CTest注册/验收矩阵必须同名，全部待实现。
分组：G0=10、G1=5、G2=10、G3=18、G4=10。详见 [TEST_PLAN.md](TEST_PLAN.md)。

本次实际执行的命令（仓库根目录）：

```bash
python3 dev/dependencies/run.py cmake -S tests/predictive_roi -B build/roi-framework-v4 -G Ninja
python3 dev/dependencies/run.py cmake --build build/roi-framework-v4 --target roi_framework_headers --parallel 2
python3 dev/dependencies/run.py ctest --test-dir build/roi-framework-v4 --output-on-failure
python3 dev/dependencies/run.py cmake --build build/dependency-probe --target sp_production_headers --parallel 2
```

配置/构建/CTest命令退出码均为0。29个独立标准库接口头文件和1个契约翻译单元通过编译，
选项为-Wall/-Wextra/-Werror/-pedantic。真实Eigen/OpenCV/OpenVINO的8个生产头文件目标构建通过。
CTest为 **1项接口编译通过、53项行为Skipped**；其100%汇总不代表54项算法行为通过。
未再次执行依赖模型推理、完整整车构建、录像/真实屏刷新/目标硬件/实车或训练。
本机macOS ARM与目标Linux/SDK/ROS2平台边界仍见 [依赖记录](../../dev/dependencies/README.md)。

本次修改前已保存SHA256清单与审阅文本；最终保护/链接/声明检查结果记录在VALIDATION.md，
局部差异保存在build/review-v4/，这些本机审阅产物不提交。

最终静态检查：53个行为ID在声明/注册/验收矩阵和实际CTest注册完全一致；25个本地链接/锚点有效；
YAML语法及默认ROI关闭/几何目录为空通过；git diff --check和新增文本行尾检查通过。
28个框架头文件未发现函数体模式，121个受保护源码/模型/原配置/依赖文件SHA256无变化。
相对本次修改前更新25个文件、新增13个文件，原V2/V3历史记录及此前修改保留。
