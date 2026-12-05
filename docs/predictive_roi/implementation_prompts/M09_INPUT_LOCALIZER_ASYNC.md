# M09：预热模型池、输入调度、可选局部定位及异步绑定

把本文件整体交给一个有仓库访问能力的实现模型即可。若源码位于独立副本，替换工作路径，不能遗漏未跟踪V4文件。

# V4 实现任务的统一约束

日期：2026-12-02（Asia/Shanghai）。以下是给实现模型的工作指令；提示词包本身不代表已开始实现。

你是负责本次工程任务的模型。实现模块读取当前源码和测试后直接实施代码与测试，不只返回设计、伪代码或TODO；R00只做独立审查与对抗测试。只在确实缺失的设备/资产/几何信息上询问；继续完成不依赖它们的工作。不要假定签名存在就意味着函数已有定义。

## 先核对输入

实际主仓库：/Users/angelina/Documents/ChatGPT/RobotMaster/sp_vision_25。
公开基线HEAD：bd9f5e798fa3c6dd3b483ae6627796afb41c608d；分支：codex/predictive-roi-framework。
快照和分工资料位于docs/predictive_roi/implementation_prompts/（SOURCE_SNAPSHOT.json、TASKS.json、TEST_OWNERSHIP.json）。
以本任务收到的冻结源码副本和SOURCE_SNAPSHOT.json为准，不能只checkout该HEAD：V4有未提交和未跟踪文件。
先检查cwd、适用AGENTS.md、git状态、远程、源码和依赖。不要操作父工作区仓库。
必读docs/predictive_roi/FRAMEWORK_V4.md、TEST_PLAN.md、本模块头文件、原实现和本提示词的模块部分。
没有文件访问能力时先要求提供这些源码/测试；不能编造已经读过文件或已经运行命令。

V4文档中的“本轮不填函数体/不改原.cpp”描述已结束的框架交付阶段；本提示词被实际下发时，授权仅在所分配范围实现，不是要求继续停在声明阶段。

当前证据：V4是声明框架，2026-12-01记录为29个接口头文件编译通过、1项接口检查通过、53项行为Skipped。
这不是53项算法通过，也不是完整工程可运行。本次实现后必须重新给出实际结果。

## 不可破坏的契约

1. 主链路保留真实检测→PnP→整帧关联/更新前门控→EKF→原Aimer/Shooter。像素域EKF/MAP暂缓。
2. 新屏结构、物点、尺寸、安装和刷新未知，不猜常量。未知目标只检测/采样；合法PnP几何仅缺ROI支撑时全图继续跟踪并可正常续期。未知的另一候选不清空合法目标。
3. 权重、点义、类别映射、物理ID、刚体坐标、几何/标定版本必须一致。框四角、亮斑质心和预测点不能充当真实物点。
4. 相机SDK返回/CAN接收时间不自动等于曝光/采样时间。缺姿态可检测，但不授予本帧测量更新/预测裁剪/新鲜控制资格。
5. ROI查询只读值快照，使用本帧姿态，预测到本帧图像时刻。禁止负dt，禁止写正式滤波、修改收敛计数或刷新真实观测时间。
6. 主检测每帧最多一次；周期全图替代ROI，同帧漏检不追加全图推理。G3固定640；全向和G4局部网络推理另计预算/耗时。
7. 裁切一次、恢复一次。角点/框/中心/norm一致，恢复后PnP使用原图K/D，不叠加旧offset或第二次云台像素补偿。
8. 同一prior做整帧一对一关联；一个检测的多个PnP解是备选解释。门控用更新前r/S，角度环绕，R与更新一致。
9. 初始化消费真实观测一次；无prior不伪造NIS。多个不同装甲可以各贡献一次，但每帧至多一个正式状态事务。
10. CandidateUpdateResult不是CommitReceipt。私有Target提交由Tracker调用；候选计算不续期。相同帧/旧revision/错代次/错资产提交拒绝，不部分写回x/P、模型、时间或账本。
11. 跳过Tracker仍返回当前FrameKey反馈，不能复用旧found/命令。Aimer只预测副本，未来命中状态不写Tracker或当前ROI。
12. C/R锁定相同PnP、权重、几何、定位、时间、Q/R、关联和控制，只改变检测视图。公共原函数修复可能影响U，须由M00明确隔离或保存独立原始参考，不能伪称U不变。
13. 不确定性、档位、校准R、局部模型默认关闭；缺真实资产不得伪造可用。confidence不是定位方差，小P不是识别可靠证明。
14. 样本默认未标注，含原图/失败片段且有磁盘、事件、内存字节和帧数上限。先按拍摄场次分集，再裁剪/增强。
15. 软件、合成、录像、硬件、实车分开报告；无独立标签不报准确率/真实ROI覆盖率，无目标设备测量不报硬件P95/P99或命中率。

## 文件和接口协作

使用M00冻结的独立源码副本及批准的依赖补丁集，不在同一脏目录并发修改。不得重置/覆盖用户修改或自动推送。
本模块只直接修改分配的实现.cpp和自己的tests/predictive_roi/implementation/<模块ID>/及deliverables/predictive_roi/<模块ID>/。
所有公共头文件、原入口、中央CMake/注册、运行配置归M00；需要改变它们时提交最小interface.patch和原因。
在私人副本可临时应用该补丁验证，但交付时单列，不能把公共改动混入模块源码补丁。
前置按能力交付而非等待整模块：M01纯运动先行，M10原R基础先行，M07日志基础先行；事务/Tracker和回放随后真实联调，不能用生产桩掩盖循环依赖。
依赖尚未交付时可实现独立部分与测试；测试替身必须标明，仅证明该单元，最终联调必须换成真实依赖。
禁止为了链接通过提供恒成功、全零位姿、空检测或无条件放行的生产占位实现。
新增.cpp不会自动进入原tasks/auto_aim/CMakeLists.txt的显式源列表：提交接入补丁，由M00整合。
不要直接批量删除pending_cases或把真实失败改成Skipped。只有实际行为测试接入后，M00才替换对应待实现注册。
未知数值资产与接口缺口用结构化报告交给M00；可由源码确定的普通实现选择自行完成，不反复询问用户。

## 构建和测试

同机可用项目隔离依赖：OpenCV4.10、OpenVINO2024.6、Eigen3.4、Ceres2.2等，见dev/dependencies/README.md。
在独立副本中可调用原仓库绝对路径dev/dependencies/run.py来使用原.deps/env，无需复制或重装环境。
其他机器使用自身真实依赖并记录版本；macOS ARM不能假装拥有Linux SocketCAN、厂商ELF SDK或ROS2/sp_msgs。
原根CMake还有硬编码OpenVINO路径和Linux架构检查；不能为了显示成功伪造平台/SDK头文件。
模块需创建自己的可运行测试CMake，源码引用真实模块实现；测试目标不得发送CAN/ROS或依赖实车。
至少提供独立数值参考、负例/边界及状态副作用检查，不用被测实现生成全部期望值。
使用ASan/UBSan检查适用的真实代码；不要写一个安全示例通过后声称原缺陷修复。
OpenVINO若因沙箱JIT失败，如实记录并按执行环境规则处理，不能换假后端掩盖。
历史命令只作入口，自己的新增测试必须真实构建/运行并给退出码；未执行项目单独列出。

## 交付格式

在deliverables/predictive_roi/<模块ID>/交付：
- HANDOFF.md：实现范围、明确未实现/受限项、接口变化、真实命令/退出码、对应验收ID结果及集成顺序。
- change_manifest.json：冻结snapshot ID、依赖版本、文件路径、修改前/后SHA256；新增文件的before为null。
- 模块源码补丁或新增文件；interface.patch、build-integration.patch单列，只供M00先检查后应用。
- 需要的数据/硬件/标定与最小获取方式。缺资产不伪称完成，资产门控/默认回退仍应实现并测试。

报告状态逐项区分：已实现且已测、已实现未验证、依赖未就绪、缺资产、平台未验证。不要只写“全部完成”。


---

# 你的模块任务

模块：M09。阶段：P4条件扩展。
前置交付：M00、M03、M04、M06。
本模块实现目录的测试路径：tests/predictive_roi/implementation/m09/。
交付目录：deliverables/predictive_roi/m09/。

## 文件权限

只直接修改下列实现文件；所有公共.hpp与中央构建/配置变更单列补丁交M00。
- tasks/auto_aim/roi/resolution.cpp（不存在时由你创建）
- tasks/auto_aim/roi/async_binding.cpp（不存在时由你创建）
- tasks/auto_aim/observation/localizer.cpp（不存在时由你创建）

## 附加必读源码

- tasks/auto_aim/roi/resolution.hpp
- tasks/auto_aim/roi/network.hpp
- tasks/auto_aim/observation/localizer.hpp
- tasks/auto_aim/yolo.hpp
- tasks/auto_aim/yolos/yolov5.cpp
- tasks/auto_aim/yolos/yolo11.cpp

## 必须实现或核查的接口

- PreparedModelPool::prepare
- PreparedModelPool::infer_and_decode
- estimate_projected_feature_scale
- choose_roi_and_input
- validate_resolution_assets
- PreparedKeypointLocalizer
- validate_localizer_assets
- validate_async_result_binding

## 具体实施要求

1. 默认关闭；先实现真实资产检查、固定640回退和可控调度测试。当前没有已验证320或新屏局部模型，不能复制640声明成320，不能伪造已预热或自行训练结论。
2. 模型池在启动加载/编译/预热并检查真实input/output shape、dtype、布局、点义/语义兼容和解码。每帧只选已有实例，禁止reshape/compile。
3. 实际张量与解码一起支持档位；复用M03已验证的分支解码/finish_decoded_frame契约，不能在本模块复制一套与其分叉的offset/NMS/点序逻辑。需要接缝补丁交M00。
4. 联合ROI与输入选择，ROI扩张后重算预测特征网络像素；结合有时效/代次约束的上一轮真实质量，不能用本帧未来检测质量决定本帧输入。
5. 保持时间/滞回按真实时刻，流/目标代次改变清理历史。记录compile/warmup和实际切档耗时，缺测量保持空，不说切档零成本。
6. 局部定位独立检查真实模型/张量/物点定义/预热和额外预算，保留ID及原图坐标；G3额外推理数为0。不得与legacy_lightbar隐式叠加，缺点不以预测补齐。
7. 异步仅实现结果绑定验证，不擅自接旧多线程执行器：job拥有原图/输入/变换/配置/几何/variant/截止时间，乱序/错流/错资产/超时拒绝，旧结果不使用全局当前ROI。
8. 真实640模型编译/推理和合成调度/绑定测试分开报告；缺其他档位资产时明确该功能不可启用，仍把门控和软件逻辑实现好。

## 本模块主责验收ID

- g4_resolution_missing_assets_disabled
- g4_resolution_tensor_decoder_shapes
- g4_resolution_joint_pixels_hysteresis
- g4_async_frame_asset_binding
- g4_localizer_asset_and_budget_gate
以上仅是主责，不限制有价值的边界测试。跨模块用真实依赖联调后才提升验证级别。

## 测试执行入口

在自己的源码副本中先创建本模块真实可运行测试目录及CMake；以下是完成后应执行的命令，并非已有结果：

```bash
SP_VISION_DEP_RUNNER="/Users/angelina/Documents/ChatGPT/RobotMaster/sp_vision_25/dev/dependencies/run.py"
python3 "$SP_VISION_DEP_RUNNER" cmake -S tests/predictive_roi/implementation/m09 -B build/implementation-m09 -G Ninja
python3 "$SP_VISION_DEP_RUNNER" cmake --build build/implementation-m09 --parallel 2
python3 "$SP_VISION_DEP_RUNNER" ctest --test-dir build/implementation-m09 --output-on-failure
```

若不是同机或模块阶段不适用上述构建，说明差异并给真实替代命令。M00应给全量集成入口，R00按实际阶段执行独立复核。
不要把尚未创建的目录/尚未执行的命令写成“通过”。

## 完成判定

真实可用资产部分可运行，缺模型不启用；张量/解码一致、无逐帧编译、历史质量无因果循环、局部额外预算和异步绑定负例通过。320/新屏部分没有资产就保留未验证状态。

先给出简短源码核查与实施顺序，然后直接开展授权范围内的实现/验证，最后按统一交付格式报告。不要停在“可以实现”。

