# 2026-12-05 当前工作树集成复核

本记录以第八轮复核为最新结论。第七轮及更早记录保留为累计修复历史；本轮四项 P2 及复核追加的逐观测来源门控残留见下节。硬件和资产缺项不用于解释这些软件失败。未提交或推送。

## 第八轮修复：最终审核四项 P2 与来源门控

2026-12-05 最终审核补充探针复现的四项 P2 已在本工作树修复；随后的只读复核又发现逐观测变换的异常来源门控残留，已一并修复。中央注册仍为 131 项，130 Passed、1 Skipped、0 Failed。

| 问题 | 生产修复与永久验收 |
| --- | --- |
| 局部定位质量记录沿用主检测器变换 | 单条观测可携带自己的真实 `core::FrameTransform`；局部定位按观测保存裁剪、实际整数缩放与补边，质量记录优先使用该变换，并拒绝跨帧串用。真实 64×64 局部模型 + 640×640 主检测器的 FrameProcessor 端到端覆盖：质量记录为 64×64/本观测裁剪，64 档校准资产接受、640 档拒绝。 |
| 精修只改 Armor.points | 精修成功后 Armor 的 points、center（四点均值）、box、center_norm 全部从同一最终定位结果更新；不再保留旧检测框/中心。端到端断言中心、归一化坐标、框与精修角点一致。 |
| 显式 physical_points 未随精修替换 | 显式 ID 的新像点用同一组精修角点替换，旧检测逐点协方差与索引协方差/标定键清空；非法显式对应整条拒绝，不用预测点补齐。直接断言精修后 physical_points 与 geometry.corners 相同、旧标定不残留。 |
| U 回放把保留的旧 targets 当作本帧找到 | 旧 Tracker 记录本帧真实观测结果 `last_frame_found()`；U 回放改用该事件，与 C/R 的 `found_this_frame` 同义。覆盖“画面只有 other 类、旧目标 temp_lost 仍返回”的片段，断言 retained=1 但 observed=0。 |
| 错帧/损坏的逐观测变换被批次变换洗白 | `make_quality_record` 保留观测自己的原始变换，不再回填本帧批次变换；校验 key 属于本帧、原图尺寸、裁剪范围、resized/padding/scale 自洽。失败时 `transform_source_valid=false` 并记录原因，校准 R 明确拒绝并回退原几何 R，合法同帧正例保留。覆盖错帧异尺寸、错帧同尺寸、同帧 crop/scale 损坏三类负例。 |

永久验收扩展在 `round7_regressions`（148→176 断言），中央 CTest 全部通过。独立审核探针重新链接本轮生产对象后输出：

```text
EXPLICIT_POINT_MISMATCH refined_corner=(437.500000,306.857143) authoritative_point=(437.500000,306.857143)
PROCESSOR_GEOMETRY corner_mean=(1000.000000,450.000000) armor_center=(1000.000000,450.000000) normalized=(0.500000,0.450000) box=(438,307,1125,286)
QUALITY_PROVENANCE weights=audit_localizer network=64x64 crop=1500x501 actual_localizer=64x64
LOCALIZER_NOISE size=64 bound=1 calibrated=1
LOCALIZER_NOISE size=640 bound=0 calibrated=0
U_TRACKER_FOUND state=temp_lost retained=1 observed=0
PROVENANCE_CASE case=valid ... calibrated=1
PROVENANCE_CASE case=stale_frame ... record_frame=1 recorded_network=64 calibrated=0
PROVENANCE_CASE case=invalid_crop ... calibrated=0
PROVENANCE_CASE case=stale_same_size ... record_frame=1 recorded_network=640 calibrated=0
PROVENANCE_ASSERTIONS checks=4 failures=0
```

文档边界：`VALIDATION.md` 仍是 SOURCE_SNAPSHOT 引用的冻结历史文档，原内容与 SHA256 保持不变；`README.md` 已明确指向本记录并标注该页为历史。真实录像/独立标签、真实局部定位权重与标定、目标硬件与实车仍未验证。

## 第七轮修复与证据

| 问题 | 生产修复与永久验收 |
| --- | --- |
| 跳过帧重新获得恢复控制 | ProcessedFrame 导出本次实际 eligibility。恢复控制新入口接受 ControlInput，必须继承该结果的资格和同帧 feedback；拒绝 skipped/skip、无更新许可、键/图像时刻不一致。重新检查年龄只收紧原许可；sentry 在辅助相机决策前与发送前共用继承资格，final_recovery 还要求最初 recovery_permitted。原始帧三参数接口缺本次处理依据，保留签名但始终拒绝。真实 FrameProcessor 的重复、乱序、合法失锁和下一正常帧均覆盖；正常搜索正例保留。 |
| 局部定位逆缩放错误 | checked 局部定位按实际 resized_w/crop.cols 与 resized_h/crop.rows 分别逆变换；normalized 先转网络像素后共用。真实 OpenVINO CPU 合成模型执行 prepare/warmup/refine，覆盖 absolute/normalized、宽高取整、奇数窗口、左上/右下边缘及高窄窗口；检查各角点的独立数值期望及 ID。原例 y 恢复为 593.1428571429，误差小于 1e-6 像素。 |
| 边缘最小 ROI 失效 | G3/G4 共用 fit_minimum_crop，扩到完整最小宽高后向图内平移；保留已有窗口和奇数尺寸。图像容不下最小尺寸则回全图；最大面积预算在扩张后仍检查。G4 margin=0 也不绕过最终尺寸校验。四边四角、64×64/65×67、零/非零余量、图像过小及面积超限均覆盖。原例不再返回 49×68，而是合法 64×69。 |

原 build/review-round7-probes/probe.cpp、run.py 未修改，9 个断言、0 失败。永久 round7_regressions 注册中央，保留原 9 个断言并扩展为 148 个断言，全部通过。旧 dec04 永久恢复控制测试传入实际所需的资格/反馈，合法恢复、坏姿态、零四元数及过期的有效断言均保留；原始独立探针没有改写。没有用恒拒绝替代正常恢复功能：真实正常失锁帧和跳过后的下一合法帧明确获准。

中央 configure/build/CTest：131 项注册，130 Passed、1 Skipped、0 Failed。ASan/UBSan 所选 45 项全部通过，其中 44 项运行时检查及 1 项实际 sentry.cpp 入口编译；对实际入口独立执行 -fsyntax-only 也通过。第一轮原独立检查 9/9，第二至第七轮分别 9/9、20/20、5/5、7/7、12/12、9/9；第五轮异步错配探针也通过。

证据：round7-reviewer-probes.log、round7-regressions.log、central-ctest.log、asan-ubsan-ctest.log、sentry-entry-syntax.log。补丁重新生成后在临时目录实际应用，并逐项核验变更文件和日志 SHA256。真实录像、独立局部定位权重及标定、Linux 整车和实车仍为独立未验证项。

```sh
python3 dev/dependencies/run.py python3 build/review-round7-probes/run.py
python3 dev/dependencies/run.py ctest --test-dir build/current-review -R '^round7_regressions$' -V --output-on-failure
```

以下第六轮及更早记录为累计修复历史。

## 第六轮修复与证据

| 问题 | 生产修复与永久验收 |
| --- | --- |
| 前哨站先积分后限速 | propagate_raw 在局部输入副本上先限制收敛前哨站转速，再执行 F*x；F/P/Q 协方差传播保持原公式。独立数值期望检查 yaw=0、w=±8、dt=.1 的结果 yaw=±.251、w=±2.51，而非只比较共用内核的调用方；另覆盖未收敛、正负低转速及查询不修改输入。 |
| lost 旧模型阻挡重捕获 | 数值状态保留用于诊断与资产失效检查，lost 不再据此关联。合法新候选直接执行一次 initialization，generation 和 revision 各推进一次，不在同帧先 reset 再初始化；成功时清空收敛、更新计数、切板计数、jumped、last_id 等旧目标历史。检测期漏检及 temp_lost 真正耗尽均通过真实帧进入 lost，然后由 three 重捕获 four；重复帧独立于状态拒绝。 |
| 无时间依据的兼容更新 | legacy_unverified 只保留检测；bounded 兼容更新必须同时有有限非负误差界、显式有限正容限，且误差在限内。缺界、缺容限、负数、非有限和超限均拒绝更新/裁剪。真实 timing→query→aligned_pose 无校准链不能初始化、进入 EKF 或续期；合法 bounded 的真实工厂链保留正例。 |
| 生产校准噪声无法绑定 | checked Solver 保留几何/位姿来源，Tracker 在门控前按本帧真实质量、观测 ID、几何键、权重/点义和网络尺寸选择唯一合法资产，绑定局部 hypothesis.noise_calibration_key。显式键不覆盖，多个同等匹配不按首项选择。YAML 解析完整 payload，包括有限 4×4 数值矩阵；继续调用原资产/PSD 校验。相同 R 进入门控和后验；运行日志持久化实际 calibration_key、used_calibration、fallback_reason 和 measurement_R。 |

原 build/review-round6-probes/probe.cpp、run.py 未修改，12 个断言、0 失败。永久 round6_regressions 已注册中央验收，75 个断言、0 失败，保留原 12 项，并增加上述正反例。真实 YAML→Solver→Tracker 的合法噪声资产改变创新统计及后验均值/协方差；用独立 χ²(4) CDF 在两个 NIS 之间设置共同门限，验证仅改变 R 即改变实际接受结果，拒绝测量不消费、不续期。权重、点义、尺寸错配、资产歧义及匹配资产不是列表首项均覆盖。夹具明确为 synthetic，不代表已有实测校准。

旧 M02 的“compat 可用 legacy_unverified 更新”断言按新明确要求改为拒绝，bounded 的正例保留。M05 拒绝续期夹具先通过真实五帧建立 tracking，再测拒绝/短漏检，原有效断言保留；M06 Aimer 夹具在成功初始化清理历史之后，显式设置所需“已切板”状态，旋转对比断言不变。

最终中央 configure/build/CTest：130 项注册，129 Passed、1 Skipped、0 Failed。ASan/UBSan 所选 41 项全部通过：40 项运行时验收及 1 项实际 sentry.cpp 入口编译检查；另对真实 src/sentry.cpp 独立执行 -fsyntax-only，退出码 0。第一轮原独立检查 9/9，第二至第六轮分别 9/9、20/20、5/5、7/7、12/12；第五轮异步错配探针也通过。

本轮证据：round6-reviewer-probes.log、round6-regressions.log、central-ctest.log、asan-ubsan-ctest.log、sentry-entry-syntax.log；此前各轮原探针也重新链接当前生产对象，日志副本已刷新。补丁和所有文件及日志的 SHA256 由 package_integration.py 重新生成并实际应用核验。

复现本轮原探针及永久验收：

```sh
python3 dev/dependencies/run.py python3 build/review-round6-probes/run.py
python3 dev/dependencies/run.py ctest --test-dir build/current-review -R '^round6_regressions$' -V --output-on-failure
```

以下第五轮及更早记录为累计修复历史。

## 第五轮修复与证据

| 问题 | 生产修复与验收 |
| --- | --- |
| 非法后验被正式提交 | validate_commit_candidate 统一执行完整 validate_estimate，而非仅检查有限值。真实 PnP/关联的低 NIS 负半径后验被拒绝，不写 x/P、时刻、revision、代次或真实观测时间，不消费观测、不置 found。本实现保留原正式状态。另用零创新、合法半径、非法协方差单独验证原子拒绝，避免被半径失败掩盖。 |
| IMU 结果重新贴标签及长空档 | make_aligned_pose 验证原 requested_time 与本次查询一致、区间严格有序且实际包围。FramePolicy 增加 max_imu_sample_age 与 max_imu_interpolation_span，省略时分别继承 max_pose_age 和其两倍；按真实样本区间检查，不用重填的 image_reference_time 替代样本年龄。正常短间隔、错误请求、逆序、不包围及显式跨度限制均覆盖。501ms 插值仍可有校准质量标记，但不能通过帧更新或裁剪许可。 |
| 不可初始化候选阻断合法目标 | 在业务选择前筛选完整规则、半径/P0、资产绑定及可提交候选；缺规则/非法候选记录拒绝并继续。每帧仍只提交一次。覆盖另一个候选误差更低、甚至业务优先级更高但无规则时，合法目标仍可初始化。 |
| 首次业务优先级丢失 | 观测批次保留最终 Armor.priority。先按优先级、再按当前原图实际中心距离选择检测；同一检测内部比较合法 PnP 解的重投影误差。成功初始化保留所选业务优先级。多目标及同优先级/反转输入顺序回归覆盖。 |
| C 全图漏后端校验 | validate_runtime_config 对 C 和 R 实际调用 validate_backend；缺 detect_frame 支持、固定尺寸不符、空权重/点义均启动拒绝。U 保留原能力契约。正例提供完整后端声明，原有缺阈值断言保留；不再把空 capabilities 当作合法 corrected 后端。 |
| 异步未绑定观测资产 | InferenceJob 按值冻结 expected_definition；逐项比较结果权重和关键点定义。匹配正例、各自独立错配、同时错配及缺预期定义都覆盖，不从当前全局几何反推定义。旧异步夹具补齐新接口所需身份，原有有效断言保留。没有新增异步执行器。 |

原 build/review-round5-probes/probe.cpp、run.py、async_probe.cpp、async_run.py 未改动。主探针 7/7 通过，异步错误定义被拒绝；日志 round5-reviewer-probes.log、round5-async-reviewer-probes.log。永久 round5_regressions 为 33 个断言，round5_async_regressions 为 5 个断言，全部通过；详见 round5-regressions.log。

以下第四轮及更早记录为累计修复历史。

## 第四轮修复与证据

| 问题 | 生产修复与验收 |
| --- | --- |
| 物点 ID 未参与 PnP | checked PnP 按物点 ID 与像点 ID 连接，三维/二维容器均可重排。当前四点适配只接受 ID 集合 0,1,2,3；没有显式 physical_points 时 corners[i] 明确表示 ID i。存在显式像点时必须全部唯一、有效、有限且完整，禁止无效载荷回退 corners。启动配置校验同步拒绝当前适配不支持的已声明物点集合。通用几何形状检查的三点契约保留，不据此授权四点网络 PnP。 |
| lost 仍裁剪 | 快照预测和调度器分别阻断 lost。真实 Tracker 首帧初始化后漏检进入 lost，下一帧立即全图；不等 recover_after_miss。真实测量序列到 tracking 及正常短 temp_lost 的裁剪正例保留。 |
| 姿态与图像时刻未绑定 | evaluate_frame 要求 pose.image_reference_time 等于 timing.image_time，错绑禁止更新和裁剪，保留检测。覆盖前后相差 16ms 的姿态，即使仍在 20ms 年龄界内也拒绝。 |
| 严格策略放行 bounded | require_verified 观测策略只接受 verified；bounded 必须显式采用兼容观测策略，裁剪策略和误差界仍独立核对。覆盖严格拒绝、仅兼容观测仍不准严格裁剪，以及双方显式兼容的合法正例。 |

未修改 build/review-round4-probes/probe.cpp 或 run.py。独立复现 5/5 通过：物点存储反转后世界 yaw 保持一致，非法物理像点返回零候选，lost 执行 full_search，严格 bounded 及错绑姿态均拒绝更新/裁剪。

永久 round4_regressions 共 37 个断言通过，包含原五个负例和上述正例，另覆盖物点/像点同时重排、显式像点优先于旧 corners、重复/无效/缺失/额外/非有限像点拒绝、实际 YAML 启动加载校验及调度器独立失锁防线。旧 G4 合成夹具在注入有效 Target 时同时显式设置 tracking 状态，原数值与编排断言保留。原三点几何验收保留且通过。

本轮日志：round4-reviewer-probes.log、round4-regressions.log、central-ctest.log、asan-ubsan-ctest.log。以下第三轮及更早记录为累计修复历史。

## 第三轮修复与证据

| 问题 | 修复及验收 |
| --- | --- |
| sentry 入口类型错误 | 两处 issue.path 改为 issue.field。中央直接编译实际 src/sentry.cpp 的 sentry_entry_compile 对象目标，并用同一实际文件执行独立 -fsyntax-only 检查；不是截取片段或替代 main。CBoard 的 SocketCAN 私有持有改为不透明 unique_ptr；ROS2 公共接口前置声明实现类型，泛型发布器移至 ros2_publisher.hpp。平台 .cpp 仍包含真实 Linux/ROS 头，未伪造 SDK。 |
| 原配 U 启动被拒 | 合并 configs/sentry.yaml 的重复 min_confidence，值仍为 0.8；严格重复键检查保留。NIS 必填要求仅用于 corrected。round3_regressions 直接读取原配 sentry.yaml、standard3.yaml，无 YAML 重序列化预处理。普通消费者依赖检查明确区分 U 默认合法与 corrected 缺阈值非法。 |
| 原 Tracker 角速度丢失 | 新增只读 motion_state，Aimer 使用真实运动值，不依赖 corrected 资产快照。真实旧 Target 的 w=8 会随高转速延时改变选板；原 Tracker 返回的 Target 也覆盖。旧目标的 corrected 快照仍不可用，不伪造 ROI/时间/几何资格。 |
| 收敛前哨站传播不同 | 成功测量提交维护收敛字段；只读导出、纯传播及 corrected Target 预测共用收敛判定和模型规则。正负转速、收敛阈值前后，比较 core/ROI/Target 副本的 x/P，并检查查询不写正式状态。 |
| 重复 ID 被消费 | 有歧义的证据或最终 Armor ID 全部隔离，保留其它唯一 ID；构建拒绝原因合并到 Tracker 输出。覆盖冲突类别/角点、不能初始化、不能消费测量或刷新观测时间。 |
| NIS 概率契约不一致 | 实现四维卡方 CDF 的通用分位反解，支持全部有限 (0,1) 概率；非法概率启动拒绝。覆盖多组概率及独立 CDF 检验，并验证 .975 的真实 PnP 第二帧正式测量提交。 |
| G4 调度历史不推进 | 主推理与局部网络预算分开。FrameProcessor 明确传 G3=0 或已启用 G4 的局部预算；合法反馈更新处理帧、全图及观测时钟，漏检不续期。覆盖周期全图、漏检恢复、预算超限。拒绝原因写入 feedback.scheduler_issue 并记录运行日志，不再静默忽略。 |

独立原探针 build/review-round3-probes/probe.cpp 与 run.py 未改动：20 个断言，0 个失败。round3_regressions 已注册中央，159 个断言通过；实际入口编译另以 sentry_entry_compile 注册。日志为 round3-reviewer-probes.log、round3-regressions.log、sentry-entry-syntax.log。原 sentry_issue_compile.cpp 仍保留其错误的 issue.path 访问作为诊断原件；修复后的生产入口实际编译成功，不把该旧诊断片段改成通过。

以下第二轮记录保留为历史及累计验收映射。

## 第二轮修复与新增证据

本次重复复核确认：上述五项生产修复已经保留在当前工作树，未重复改写算法。永久验收进一步扩为 38 个断言：除原有 YAML 闭环、流/目录切换、映射正反例外，直接验证 2/3/4 板候选通过真实 Target 初始化事务、Target 枚举及 Aimer 实际选板后仍重建所消费的装甲；新标定重新初始化后，旧标定的正式测量被 calibration_mismatch 拒绝，且 x/P、revision、状态时刻、资产和真实观测时间完全不变。该失败路径使用已有私有事务测试接缝，不改生产可见性。

- YAML 解析保留权重、关键点定义、feature_kind；物点接受按顺序编号的坐标序列或显式 id/position_m 映射。初始化规则从 geometry_definition_key 引用整份目录几何，可派生未重复声明的类别及目录版本。启动验证调用真实几何目录和初始化校验器，包括物点退化/重复 ID、P0 半正定、合法模型数和目录绑定。
- 初始化 yaw 直接取被消费装甲的世界系 yaw，与 Target 观测方程、core 枚举和 Aimer 的中心减半径约定一致，不再额外减 π。2/3/4 板模型经 dt=0 推进后，第 0 块装甲重建已消费的位置和朝向。
- ROI 查询在检测前拒绝旧 stream_epoch 和旧 geometry_catalog_revision。Tracker 只读快照也检查当前目录版本及几何存在；清空调度历史不能再让旧先验恢复裁剪资格。
- reset 仍按旧资产验证事务，但成功后的空状态解除旧标定绑定并清空接受观测时间；下一帧能用新标定初始化。正式测量提交的标定不匹配校验保持有效。
- 类别解析仅接受观测与几何都明确声明 armor_properties_v1；缺失、不匹配或相等但未知的映射键均拒绝。v5/v11 生产解码器显式填写其支持的映射键。

`round2_regressions` 将原复现行为纳入中央验收，并增加真实 YAML→非空 v5 布局合成张量→生产解码/过滤→受检 PnP→正式初始化，两种物点格式均执行。旧 M04/M06 合成夹具补齐其正例应有的映射键和源流身份，原有 PnP/数值/只读断言保留。配置格式见 [CONFIGURATION.md](../../../docs/predictive_roi/CONFIGURATION.md)。

独立入口 `python3 dev/dependencies/run.py python3 build/reviewer-round-probes/run.py` 未修改，重新链接当前生产对象：9 个断言，0 个失败。日志在 round2-reviewer-probes.log；永久验收明细在 round2-regressions.log。

## 软件结果

中央 CTest：131 项注册，130 Passed、1 Skipped、0 Failed。原始审阅 probe 源与构建规则未改动，重新链接 current-review 生产对象：9/9 Passed。ASan/UBSan 构建选定 45 项检查：45/45 Passed，其中 44 项运行时验收和 1 项实际入口编译检查；ASAN_OPTIONS=detect_leaks=0（当前 macOS 不支持 LeakSanitizer），UBSAN_OPTIONS=halt_on_error=1。

| 审阅问题 | 当前生产实现及正式验收 |
| --- | --- |
| 1 Armor 清空参数 | 默认值不覆盖显式 class/confidence；四种参数构造、真实非空 v5 后处理：dec04_armor |
| 2 观测 ID | v5/v11 解码按 anchor 分配非零唯一 ID，恢复与 Armor 保留；dec04_decoder_ids、dec04_nonempty_commit |
| 3 分数/NMS | 固定输入和模型池共用各后端 finish_frame_armors，使用实际 score/min_confidence/NMS 与业务规则；dec04_postprocess_contract、dec04_nonempty_commit |
| 4 时间混用 | SDK 返回时间用于曝光映射；消费/输出时间只影响年龄；已补偿偏移不计入残余误差，任一误差未知则联合界未知；dec04_timing、m02_time_mapping |
| 5 控制策略 | 显式禁止 prediction-only 时漏检不瞄准；即使允许预测也不当作新测量射击；发送前复核年龄。全向恢复检查本帧时序/姿态，零/非法四元数也拒绝；dec04_prediction_control、dec04_control_binding、m06_control_age |
| 6 发射偏置 | sentry 贯通实际 ShootMode，调用 Aimer 的 ShootMode 重载；左/右/双发逐项比较：dec04_shoot_mode |
| 7 切板状态 | 仅成功提交后按真实 AcceptedMatch 更新 last_id/is_switch/switch_count/jumped；失败不写，实际 Aimer 选板验证：dec04_switched_target |
| 8 ROS 位姿 | 按成功提交使用的 observation_id 回填选中 checked pose，pose_valid 限制发布；dec04_ros_position、dec04_nonempty_commit |
| 9 采样硬预算 | 待写事件先占事件名额，图像+JSON 共用磁盘预算，排他创建，不覆盖；批量 flush、冲突、重启与 800 字节真实断言：dec04_sample_budget、dec04_sample_clip、m07_sample_budget |
| 10 M07 接入 | FrameProcessor 调用 consider，sentry 可控 flush；记录真实权重、拒绝/噪声/质量、年龄及实测阶段；事件前后片段含原图。回放每次重建独立 U/C/R 实例并逐帧推理；合法 C/R 比较接受。dec04_runtime_logging、dec04_replay_runtime、m07_replay_scope |
| 11 最新帧交付 | 两厂商采集线程通过 CaptureDelivery 发布，采集侧 epoch/frame_id、图像深拷贝、有限等待；sentry corrected 使用 read_latest，U 保留旧 read；dec04_capture_adapter 验证生产适配 1/2/3→3 与重连 |
| 12 依赖闭包 | decider_core.cpp 纳入 auto_aim，omniperception 只保留平台编排；root_non_sentry_dependency_check 从生产 CMake 源列表读取离线可构建子集并成功链接普通消费者，未手工额外加入 Decider |

非空闭环同时覆盖 YAML 加载配置与 C++ 数值夹具，使用明确的合成物体投影生成真实 v5 布局的非空张量，经生产 decoder→恢复→阈值/NMS→Decider→受检 PnP→Tracker，第一帧真实初始化、第二帧真实测量提交。该测试没有声称合成张量来自神经网络。真实模型另在 CPU 图像帧上执行固定输入、模型池及 U/C/R 回放。

回放新增拒绝重复/乱序/零四元数；校准缺失不自动升级 verified；帧标定与锁定规格不符显式报错。报告保留录制、标签、场次、定位/噪声/关联/配置/档位等完整实验身份。回放输入格式和采样控制见 [使用说明](../../../docs/predictive_roi/REPLAY_AND_SAMPLING.md)。

## 复现

```sh
python3 dev/dependencies/run.py cmake -S tests/predictive_roi -B build/current-review -G Ninja
python3 dev/dependencies/run.py cmake --build build/current-review -j 6
python3 dev/dependencies/run.py ctest --test-dir build/current-review --output-on-failure -j 6
python3 dev/dependencies/run.py cmake -S build/review-dec04-probes -B build/review-dec04-probes/out -G Ninja
python3 dev/dependencies/run.py cmake --build build/review-dec04-probes/out --target dec04_probe -j 4
python3 dev/dependencies/run.py ctest --test-dir build/review-dec04-probes/out --output-on-failure
```

ASan/UBSan 构建在 build/current-review-asan，CMAKE_CXX_FLAGS 为 `-fsanitize=address,undefined -fno-omit-frame-pointer`。实际选择 dec04_* 全部 15 项、m07_sample_budget、M08 缺误差保守边界、M09 联合像素选档、M10 原噪声与运行时集成，再加本轮 round2_regressions、m00_config_loader、m06_snapshot_query、M04 三项及 m01_transaction，再加 round3_regressions 与 sentry_entry_compile，再加 round4_regressions、m02_eligibility 与 m02_time_mapping，再加 round5 两项、m09_async_frame_asset_binding、M05 初始化/门控/事务三项，再加 round6_regressions、m05_rejection_no_refresh、m06_aimer_rotation_policy，再加 round7_regressions、m09_localizer_asset_and_budget_gate、m06_roi_bounds、m08_uncertainty_jacobian_reference，共 45 项检查（44 项运行，1 项编译）。日志副本为本目录 central-ctest.log、reviewer-probes-ctest.log、asan-ubsan-ctest.log。

故意移除 Decider 的 root_dependency_probe 保留为诊断，不要求它成功，也未修改其规则来掩盖未定义符号。生产依赖以正式普通消费者检查为证据。

## 验收范围与未验证项

FRAMEWORK_V4.md、TEST_PLAN.md、VALIDATION.md 为 SOURCE_SNAPSHOT 引用的冻结历史文档，保留原始内容与哈希；当前验收状态由本记录和 completed/pending 注册映射维护。

53 个原验收 ID 中，52 个映射到可执行软件验收；g4_replay_isolation_and_metric_scope 已驱动真实软件回放，不再验证零帧占位报告。g3_baseline_profile_regression 仍跳过：缺锁定场次的完整 U/C 行为回归，不能把黑图和合成闭环当成现场基线。公共 Armor 默认值修复影响 U；U 的独立旧 Aimer 策略仍保留，未宣称与原始二进制逐位不变。

以下分别保留未验证，不能归纳为“只剩一个测试”：真实录像与独立标签、目标硬件 P95/P99/内存峰值、Linux CAN/厂商 SDK/ROS2 整车构建与运行、实车控制；真实 320/局部定位模型、独立时序/姿态/定位误差标定、新屏物点/安装及刷新行为。条件扩展默认关闭，缺资产门控已测不代表资产已具备。未宣称检测精度、加速、概率覆盖或命中率收益。

本机 macOS arm64。root_non_sentry_dependency_check 证明生产离线源的依赖闭包，sentry.cpp 实际翻译单元已编译；未链接完整 Linux standard/uav/sentry 及其真实 CAN/ROS/SDK 实现。采样重启预算恢复范围是本会话完整且由采集器识别的样本，不把外部用户文件伪装为采集器产物。

## 补丁

`frozen-v4-to-current.patch` 相对 build/predictive_roi/m00-frozen 的脏工作树冻结快照生成；新增文件 before_sha256=null。`change_manifest.json` 保存逐文件前后 SHA256、补丁 SHA256 与日志 SHA256。执行 `python3 dev/predictive_roi/package_integration.py` 可重建补丁，在临时目录执行 git apply --check、实际应用并核对全部输出文件哈希。历史分模块补丁不可重复叠加到当前树。
