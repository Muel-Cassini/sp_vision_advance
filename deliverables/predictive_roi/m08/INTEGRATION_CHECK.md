# 2026-12-04 集成复核

此前记录中的“0 duplicate symbol”没有完整成功链接证据，撤回该结论。本记录替代旧的目标文件生成检查。

## 当前实现

- 公共配置校验收口为唯一实现，合法 corrected + ROI 可用。
- 中央 auto_aim 源列表及 sentry 已接入 C/R；U 分支使用独立旧 Aimer 策略。corrected 使用有截止时间的非消费式 IMU 历史和真实时间元数据，不再把旧 imu_at 插值直接标为 verified。未知时序只检测，不授予更新/裁剪许可。
- FrameProcessor::prepare_assets 在启动或帧边界加载、编译和预热；process 不编译模型。扩张写回检测边界，选档写回计划并使用实际模型池；可选局部定位进入最终角点，预算独立且默认关闭。固定输入 C 全图和 R 单 ROI 也执行真实检测。
- legacy R 共用世界系 measurement[0] 公式；选定 R 随关联候选保存，门控与后验使用同一矩阵。噪声载荷缺失、来源不符或非 PSD 时明确回退。
- 状态/姿态/测量/角点协方差共用真正的特征值 PSD 校验，允许奇异矩阵。不定输入拒绝；已知 P 与时间界独立进入保守边界。
- 档位只从允许列表选择，匹配模型路径、权重、点义、固定物理点 ID、解码契约及实际形状；不同语义模型不可切换。尺度必须属于当前帧，历史质量必须来自同流之前已完成帧，流/代次变化不继承滞回。
- corrected Tracker 导出实际控制目标副本并推进状态机。合法漏检执行一次纯预测事务，推进 x/P/时间/revision，保留最后真实观测时间；重复提交拒绝。流/标定/几何目录切换或先验超龄先清理旧状态。
- corrected Aimer 实际 aim 使用具名角速度和绝对值，正负高速对称，半径不再决定旋转分支。

## 实际执行与结果

```sh
python3 dev/dependencies/run.py cmake -S tests/predictive_roi -B build/current-review -G Ninja
python3 dev/dependencies/run.py cmake --build build/current-review -j 8
python3 dev/dependencies/run.py ctest --test-dir build/current-review --output-on-failure -j 6
```

中央：107 项注册，106 Passed、1 Skipped、0 Failed。53 个验收 ID 中 52 个映射到真实程序，1 个保留 pending。M00 全量目标也参与构建和运行。

validator_link_check 同时链接配置、pipeline、runtime、Tracker、YOLO、Decider 及真实依赖；没有忽略未定义符号的链接选项。构建退出 0，测试退出 0。

g4_runtime_pipeline_integration 使用实际仓库 v5 模型在 CPU 黑图上执行 C/R 和固定输入/模型池两种路径，检查一次主推理、一次 Tracker、一次预测、最多一次提交、重复帧零推理。黑图只证明软件接通，精度不由此得出。PnP/门控/后验、未知几何、缺支撑区域和事务另由独立合成投影测试覆盖。

审阅者三组原始 probe 源未改动，复制构建规则到 build/current-review-probes，重新链接 current-review 中当前生产对象，并补齐新增世界系回归需要的 Solver/geometry_resolver 依赖：3/3 Passed。该目录不同于仍可能引用旧对象的 build/reviewer-probes/build。

ASan/UBSan：重新构建并运行 M08 保守误差、M09 联合选档、M10 噪声、实际 C/R 运行时集成四项，4/4 Passed。ASAN_OPTIONS=detect_leaks=0（此 macOS 环境不支持 LeakSanitizer），UBSAN_OPTIONS=halt_on_error=1。未将历史 sanitizer 结果算成本轮证据。

日志副本在 deliverables/predictive_roi/integration/。测试入口与 completed_cases.cmake / pending_cases.cmake / REMAINING_SKIPPED.json 的映射由 m00_registration_audit 审计。

## 补丁和边界

中央改动已直接应用于当前工作树。frozen-v4-to-current.patch 是相对 build/predictive_roi/m00-frozen 冻结 V4 的完整代码/测试补丁；manifest 逐文件记录应用前后 SHA256。另有 M10 最小噪声载荷接口补丁。旧的分模块 build-integration.patch 仅供历史追踪，不应再叠加到已集成工作树。

唯一保留验收 g3_baseline_profile_regression：软件 C/R 单链与 U 策略分离已测，但尚无锁定场次的完整 U/C 行为回归证据。真实 320 模型、局部定位模型、时序/位姿/测量误差独立标定、新屏物点及真实概率覆盖均缺资产或未验证，默认关闭；不声明实际加速或精度收益。

本机为 macOS arm64。未构建或运行 Linux CAN、厂商相机 SDK、ROS2 sentry 整车程序，未进行硬件/实车验证；未伪造平台头文件或 SDK。
