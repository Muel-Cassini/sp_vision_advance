# M00：总集成、契约收口与真实构建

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

模块：M00。阶段：P0启动；P2/P3集成。
前置交付：无；先完成bootstrap。
本模块实现目录的测试路径：tests/predictive_roi/implementation/m00/。
交付目录：deliverables/predictive_roi/m00/。

## 文件权限

本模块是共享文件唯一owner。除下列实现文件，还可修改公共.hpp、中央构建/注册、配置和原入口；具体范围见任务要求。
- tasks/auto_aim/runtime/configuration.cpp（不存在时由你创建）
- tasks/auto_aim/roi/config.cpp（不存在时由你创建）

## 附加必读源码

- CMakeLists.txt
- tasks/auto_aim/CMakeLists.txt
- io/CMakeLists.txt
- src/sentry.cpp
- tasks/auto_aim/runtime/frame_processor.hpp
- tasks/auto_aim/roi/pipeline.hpp
- tasks/auto_aim/target.hpp
- tests/predictive_roi/CMakeLists.txt
- dev/dependencies/README.md

## 必须实现或核查的接口

- load_runtime_config
- validate_runtime_config
- load_pipeline_config
- validate_pipeline_config
- load_config
- validate_config
- validate_sample_config

## 具体实施要求

1. 你是唯一集成模型，拥有所有公共.hpp、中央CMake、测试注册、运行配置和src/sentry.cpp接入权限；其他模型只交模块源码和共享文件补丁。不要代替所有模块重写实现。
2. 第一次收到本提示词先做bootstrap：验证SOURCE_SNAPSHOT，冻结包含修改/未跟踪文件的基线；建立模块副本、契约版本、真实离线测试构建和交接清单。不能仅git worktree add就声称已复制V4，也不能擅自提交/重置当前脏目录。
3. 先形成CONTRACT_DECISIONS.md并给出最小必要契约修订：纯h/H方程从Target私有函数如何共享；初始化/重置/更新在同帧互斥；candidate的state_time与source_frame及revision何时改变；失败不续期的账本规则。
4. 明确unknown-only检测采样模式如何在空几何/初始化规则、未证实时基下启动；配置合法性与本帧域资格分开。真正请求不可用功能必须显式拒绝，不能借默认值激活PnP或ROI。
5. 核查角点修正后的证据写回接缝：现有finish_frame_armors输入是const ImageDetections，输出Armor列表。定义最终角点、质量、ID如何一致回到ObservationBatch，禁止const_cast或日志留旧点。
6. 核查Aimer公共函数修复对U的影响；为C的具名角速度/正负高速对称提供明确接缝。若无法同树保留原U行为，保存可复现独立原始参考，不把修过的U当原始基线。
7. 建立真正可链接的离线核心目标，隔离相机/CAN/ROS2与轻量算法接口。必要头文件依赖拆分由你集中处理；不要伪造Linux头或只绕过arm64判断。原显式.cpp清单必须准确接入新增源文件。
8. G4默认不编译/不启用时，核心目标不得因未定义可选PImpl析构/函数而链接失败。使用明确的构建能力/注册边界；未编译功能请求enabled必须拒绝，不能填假算法函数保链接。
9. 实现配置解析和不可变版本绑定，严格校验范围/重复键/资产映射/存储上限；不把unconfirmed升级为confirmed。校准R的实际数值模型、姿态协方差坐标和档位解码资产缺口须先收口，不让模块猜。
10. 把每个已实现验收ID从Skipped准确替换为真实测试注册，保留未实现ID的待实现状态；同名测试不能重复。按TEST_OWNERSHIP.json逐项检查证据。
11. 集成顺序为核心模块→C修正全图→R固定输入ROI→可选G4。每次接收模块先核对base hash和最小补丁，运行相关回归，最后汇总范围、实际命令、退出码和未验证项。
12. 真实入口接入由你集中完成且ROI默认关闭；外部ROS业务数据、原优先级和发送调用仍由原入口显式维护。离线测试不发送真实命令。

## 本模块主责验收ID

- g3_baseline_profile_regression
以上仅是主责，不限制有价值的边界测试。跨模块用真实依赖联调后才提升验证级别。

## 测试执行入口

在自己的源码副本中先创建本模块真实可运行测试目录及CMake；以下是完成后应执行的命令，并非已有结果：

```bash
SP_VISION_DEP_RUNNER="/Users/angelina/Documents/ChatGPT/RobotMaster/sp_vision_25/dev/dependencies/run.py"
python3 "$SP_VISION_DEP_RUNNER" cmake -S tests/predictive_roi/implementation/m00 -B build/implementation-m00 -G Ninja
python3 "$SP_VISION_DEP_RUNNER" cmake --build build/implementation-m00 --parallel 2
python3 "$SP_VISION_DEP_RUNNER" ctest --test-dir build/implementation-m00 --output-on-failure
```

若不是同机或模块阶段不适用上述构建，说明差异并给真实替代命令。M00应给全量集成入口，R00按实际阶段执行独立复核。
不要把尚未创建的目录/尚未执行的命令写成“通过”。

## 完成判定

bootstrap结束时交付冻结契约、所有权/依赖版本和可运行离线测试入口；集成结束时交付C/R真实联调结果及剩余Skipped清单。没有模块交付或硬件时如实分阶段报告，不能宣称整车完成。

先给出简短源码核查与实施顺序，然后直接开展授权范围内的实现/验证，最后按统一交付格式报告。不要停在“可以实现”。

