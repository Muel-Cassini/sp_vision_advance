# corrected 几何与初始化配置

此格式由 `runtime::load_runtime_config` 实际解析。加载后必须调用 `runtime::validate_runtime_config(config, detector.roi_capabilities())`，有错误则拒绝启动；`src/sentry.cpp` 已按此顺序执行。解析失败抛出异常，语义校验返回带字段路径的错误。空几何目录及空初始化规则表示仅检测，不授予跟踪资格。

下面是**合成测试专用**的完整 runtime 配置；相机、解算器内外参、检测模型等原有配置仍放在同一 YAML 根节点。示例中的 weights/keypoints 必须替换为实际检测后端返回的身份，并经过物点语义核实；填写相同字符串不构成真实模型或标定证据。默认部署配置继续保留空资产，不能直接把本例部署到整车。

```yaml
pipeline: {profile: corrected_baseline, revision: synthetic-config-v2}
frame_policy:
  observation_time_policy: require_verified
  crop_time_policy: require_verified
  max_pose_age_ms: 20
  max_alignment_error_ms: 3
  max_processing_age_ms: 80
association:
  nis_upper_probability: 0.95
  max_reprojection_error_px: 4
  min_camera_depth_m: 0.5
  max_observation_age_ms: 500
geometry:
  policy: require_confirmed
  use: deployment
  catalog_revision: synthetic-catalog-rev-1
  definitions:
    - definition_key: synthetic_small_v1
      evidence: confirmed
      evidence_key: synthetic_test_asset
      feature_kind: rigid_panel_corners
      weights_key: synthetic_weights_v1
      keypoint_definition_key: synthetic_corners_tl_tr_bl_br_v1
      class_mapping_key: armor_properties_v1
      rigid_frame_key: armor_rigid_v1
      armor_name: three
      armor_type: small
      pitch_rad: 0.2617993878
      pnp_object_points:
        - {id: 0, position_m: [0, 0.0675, 0.028]}
        - {id: 1, position_m: [0, -0.0675, 0.028]}
        - {id: 2, position_m: [0, -0.0675, -0.028]}
        - {id: 3, position_m: [0, 0.0675, -0.028]}
      roi_support_points_m:
        - [0, 0.0675, 0.028]
        - [0, -0.0675, 0.028]
        - [0, -0.0675, -0.028]
        - [0, 0.0675, -0.028]
initialization:
  model_rules:
    - geometry_definition_key: synthetic_small_v1
      model_kind: normal
      armor_count: 3
      initial_radius_m: 0.35
      p0_diagonal: [0.05,0.05,0.05,0.05,0.05,0.05,0.05,0.05,0.05,0.05,0.05]
      evidence_key: synthetic_rule_v1
control:
  allow_prediction_only: false
  maximum_observation_age_ms: 80
roi_samples: {enabled: false}
```

`pnp_object_points` 也接受按关键点顺序列出的 `[[x,y,z], ...]` 简写，其 ID **明确为列表下标 0..N-1**；带 `id` 的映射形式使用显式 ID。两种形式坐标单位均为米；PnP 按显式 ID 连接对应点，不按容器位置配对。当前 v5/v11 四点适配使用已声明顺序的四个点；本格式不代表已支持任意多点网络。重复 ID、非有限或退化物点由真实 `core::validate_geometry_catalog` 拒绝。ROI 支撑点可缺省，只失去裁剪资格，合法 PnP 仍可全图跟踪。

`feature_kind` 支持 unspecified、legacy_lightbar_endpoints、rigid_panel_corners、fixed_markers、indexed_emitters；confirmed 资产必须显式指定有效种类。`evidence` 支持 unconfirmed、legacy_reference、confirmed；legacy_reference 仍受已有兼容实验用途及数据集键限制。

初始化规则通过 `geometry_definition_key` 引用目录中的整份几何。`armor_name`、`armor_type`、`geometry_catalog_revision` 可省略，省略时从引用资产及当前目录派生；若显式填写则必须与目录一致。不存在的引用在加载时拒绝。`model_kind` 可为 normal、balance、outpost、base，armor_count 必须为 2/3/4，半径须有正值来源，P0 必须为 11 个有限正数；真实初始化校验器还检查协方差半正定及规则证据。空规则不猜模型。

`class_mapping_key` 当前仅支持 `armor_properties_v1` 解释器：单一 class_id 使用现有 armor_properties 表，分离 number_id 使用现有 v5 号码映射。生产 v5/v11 解码器显式写入该映射键。观测与几何缺键、键不匹配或双方同为未知键均不能授权 PnP。

状态角度采用现有 Target 观测方程：第 i 块装甲角度为 `yaw + 2πi/N`，位置为 `center - radius * [cos(angle), sin(angle)]`（四板奇数板使用半径/高度差）。初始化使用 `yaw=observed_armor_yaw`、`center=observed_position+radius*[cos(yaw),sin(yaw)]`，不额外减 π。因此 dt=0 枚举第 0 块装甲会重建被消费观测，Aimer 继续使用同一约定。

永久验收 `round2_regressions` 实际读取 YAML，经真实 v5 布局的非空合成张量、生产解码/过滤、受检 PnP，完成正式初始化；序列和显式 ID 两种格式都覆盖。并验证 2/3/4 板零时间重建、流/目录切换前全图、标定重置后重新初始化及映射正反例。该合成软件验收不代表真实模型检测精度、标定可靠性或实车效果。

## 第三轮：原路径兼容、门控概率和局部网络预算

直接读取原配 `configs/sentry.yaml` 与 `configs/standard3.yaml` 时，默认 profile 为 upstream_reference；关闭新功能时不要求 corrected 的时间/关联参数。原配 sentry 中重复的 min_confidence 已合并为一个 0.8，严格重复键检查保留，测试直接读取原文件。

`association.nis_upper_probability` 在 corrected 中必须显式提供有限的 (0,1) 数。四维测量的 NIS 使用通用卡方分位计算：反解 `exp(-q/2)*(1+q/2)=1-p`，不再限于 0.90/0.95/0.99。无配置不会伪造门控阈值，越界或非有限配置仍拒绝。

旧 Tracker/原 Target 的 Aimer 从 `Target::motion_state()` 取得真实的 11 维运动值（包括 yaw_rate）。该只读接口不返回几何/时间/FrameKey，也不会授权 corrected 初始化、ROI 或新鲜控制；corrected 快照资格仍由独立账本约束。前哨站收敛在成功测量提交时维护，快照、纯传播和控制副本使用相同规则；ROI 查询不修改收敛状态。

重复证据 ID 或重复最终 Armor ID 都视为该 ID 有歧义：隔离这个 ID 的全部候选，保留其它唯一 ID。Tracker 返回构建阶段的 duplicate_id 拒绝原因；歧义观测不能初始化或刷新测量时间。

主检测仍每帧至多一次。FrameProcessor 给 scheduler 显式传入局部网络预算：G3 为 0，启用并通过资产准备的 G4 使用 `maximum_inferences_per_frame`。局部定位计数与主推理计数分开，合法 G4 反馈推进周期全图、处理帧与真实观测时钟；漏检不续期。三参数 `update_scheduler` 仅聚合已经授权的外部反馈，不授予网络执行许可。调度失败在 feedback.scheduler_issue 和运行日志中可见。

中央构建现在直接编译 `src/sentry.cpp` 为 `sentry_entry_compile` 对象目标；CAN 与 ROS 的实现类型移出公共头后，入口类型检查不依赖伪造 SDK。该检查没有链接或运行 CAN/ROS 平台实现。需要 ROS 泛型发布器的调用方包含 `io/ros2/ros2_publisher.hpp`，其实现继续使用真实 rclcpp。


## 第四轮：物点对应、失锁与本帧姿态

当前 checked PnP 的固定四点适配明确支持 ID 集合 `{0,1,2,3}`，ID i 表示已声明关键点定义中的第 i 个角点；三维物点可以任意存储顺序。启动校验拒绝已声明可用资产中不受支持的 ID 集合；通用几何形状检查仍可描述三点等其它集合，但这不授予当前网络适配器求解许可。

当 ImageDetection.physical_points 非空时，必须恰好提供四个唯一、有效、有限且 ID 匹配的实测像点，按 ID 与三维物点连接。显式像点为该载荷的定位依据；无效、重复、缺失、额外或未知 ID 一律拒绝，不退回 corners。只有没有显式物理像点时，已核实的固定四点适配才把 corners[i] 解释为 ID i。物点容器和像点容器的重排均不得改变位姿。此限制不代表已实现任意多点网络。

ROI 查询和调度器都拒绝 tracker_state=lost，立即执行全图搜索，独立于 recover_after_miss 阈值。合法 tracking 及尚未超过策略限制的短 temp_lost 保留裁剪资格。

姿态必须满足 pose.image_reference_time 与 timing.image_time 完全一致；即使旧姿态仍在 max_pose_age 范围内，也不能用于当前帧更新或裁剪。错绑定时仍保留全图检测资格。require_verified 观测策略只接受 verified；bounded 仅可在显式 bounded_receive_time_compatibility 观测策略下更新，裁剪还须独立满足对应时间策略及误差界。

永久验收 round4_regressions 包含原独立探针的五个负例，并覆盖物点和像点重排、无效显式像点拒绝、真实 YAML 启动校验、tracking/temp_lost 合法裁剪以及严格/兼容姿态策略的正反例。

## 第五轮：事务、真实 IMU 样本与初始化选择

提交前统一调用完整 `core::validate_estimate`，验证合法模型、状态（包括各有效半径）和有限、对称、半正定协方差；有限值本身不是提交资格。测量后验不合法时，拒绝整个测量事务，不消费观测、不写 x/P、revision、状态时刻或真实观测时间。本实现保留原正式状态，不把拒绝的测量标为 found。

`make_aligned_pose` 核对 alignment.requested_time 与本次 imu_host_query_time 完全一致，以及真实接收样本区间顺序和包围关系。错误的请求或区间返回 unavailable，不能重新贴当前图像标签成为 verified。随后 FramePolicy 对实际样本时间执行许可检查：

```yaml
frame_policy:
  max_pose_age_ms: 20
  max_imu_sample_age_ms: 20         # 可选：样本在 IMU 查询轴上距查询时刻的最大距离
  max_imu_interpolation_span_ms: 40 # 可选：实际前后样本的最大间隔
```

两项新限制必须为有限正数；省略时分别继承 max_pose_age 和其两倍。corrected 启动仍要求显式 max_pose_age，因此长空档不能靠重填 image_reference_time 放行。时间轴偏移的标定资格与样本间隔许可分开：501ms 空档可产生数学插值记录，但其校准质量标记不能覆盖帧资格中的样本超龄拒绝。显式设置样本限制时，必须提供完整真实样本元数据。

首次初始化先筛选具备合法 PnP、完整 InitialModelRule、半径/P0/资产绑定且可提交的候选；缺规则或非法候选记录拒绝原因，继续考察其它候选。排序保留业务过滤后的 Armor.priority，同优先级按当前原图实际中心距离选择检测，同一检测的多个 PnP 解再比较重投影误差。成功提交后保留所选业务优先级。

`validate_runtime_config` 对 corrected 的 C 和 R 都调用生产 validate_backend，检查 detect_frame 支持、固定输入尺寸及非空权重/点义定义。ROI 关闭不会跳过这些要求；U 在新功能关闭时保留原检测接口契约。

异步 InferenceJob 增加按值冻结的 expected_definition。调用方应从实际已准备后端或所选 variant 复制 ObservationDefinition，不能在结果到达时从当前全局几何反推。结果的权重和关键点定义必须分别匹配；缺预期定义或任一错配均拒绝，包括空检测结果。这里只验证异步结果绑定，未新增异步执行器。


## 第六轮：传播顺序、重捕获及校准噪声绑定

收敛前哨站的转速约束在 `F*x` 前对局部输入副本执行，与原 Target 公式一致。例如 yaw=0、w=±8 rad/s、dt=0.1 s 时，结果为 yaw=±0.251 rad、w=±2.51 rad/s。协方差仍按原 F/P/Q 传播；查询不会修改输入。

`lost` 不再把保留的数值状态用于关联。合法新观测直接执行一次新代次初始化，而非先重置再初始化；成功后清空旧收敛、更新次数及切板历史。旧资产失效仍先走既有重置事务；事务失败不清理正式状态。detecting 漏检和 temp_lost 耗尽均适用。

`bounded_receive_time_compatibility` 的正式更新要求 `pose.quality=bounded`、有限非负的 `time_error_bound` 和显式有限正值 `frame_policy.max_alignment_error_ms`，且前者不超过后者。没有时间依据的 `legacy_unverified` 只保留全图检测，不能进入 EKF、初始化、刷新观测或授予新鲜控制。严格策略仍要求 verified。真实样本间隔和本帧图像绑定检查继续独立执行。

校准噪声在真实 checked PnP 后、关联门控前绑定。Tracker 以本帧观测 ID、几何键、质量记录来源、实际权重/点义和网络尺寸，选择唯一通过 `validate_noise_assets` 的资产，将其 calibration_key 绑定到局部位姿假设；同一 R 用于创新门控和后验。显式不同的键不能被覆盖；无匹配、多个同等匹配、非法载荷或退化位姿均保持原 R，并在 NoiseDecision 中记录结果。运行 JSON 日志持久化实际资产键、是否使用校准、回退原因及数值 R。资产不按列表首项选择。

YAML 的 `measurement_noise.assets[].payload` 现在读取完整数值载荷。格式示例见 [round6_noise.yaml](../../tests/predictive_roi/implementation/integration/round6_noise.yaml)，该文件仅为合成回归资产，不能用于实车标定。payload 必须声明 model_key、evidence_key、model_form（gaussian_measurement_covariance）、model_version、applicability、measurement_order（yaw,pitch,distance,armor_yaw）、covariance_frame（measurement_ypda）、units（rad,m）及有限 4×4 measurement_covariance；启动验证继续检查对称半正定与独立验证身份。缺载荷不会自动生成协方差。

永久 `round6_regressions` 使用独立数值期望，并经真实 YAML→Solver→Tracker 验证资产选择、门控统计和后验变化；权重、点义、尺寸错配与歧义选择保留回退断言。


## 第七轮：恢复控制与边缘坐标

`ProcessedFrame.eligibility` 保留这一次处理的原始帧资格，包括重复、乱序及其它跳过原因。恢复控制使用 `allow_recovery_control(ControlInput, FramePolicy)`：输入必须带同一结果的 eligibility、feedback、帧和输出时刻，检查非 skipped、确实执行检测、本帧更新许可，以及帧键/图像时刻一致。重新评估姿态/处理年龄只可撤销原许可；sentry 在辅助相机决策前和 CAN 发送前均使用继承的许可，最终恢复还要求第一次的 recovery_permitted 为真。正常合法失锁帧仍可搜索，不要求已有目标快照。

旧的三参数 `allow_recovery_control(FrameContext, FramePolicy, now)` 保留源码兼容，但始终拒绝：原始帧没有这次处理的序列资格，不能凭空授予恢复控制。调用方应传入真实处理反馈；旧 dec04 永久验收的合法恢复、坏姿态及过期断言迁移到新入口，保留相同正反例。

局部定位的 letterbox 内容尺寸取整后，逆变换按每轴实际大小计算：`x_original = crop.x + x_network * crop.width / resized_width`，y 轴使用自身的高度比。normalized 输出先按网络宽高转换到网络像素，随后走同一恢复路径；补边区输出继续拒绝。例如原图窗口 1500×501→网络内容 64×21，网络 y=20 对应 `116 + 20*501/21 = 593.142857`，不能沿用理想等比 scale。

G3 与 G4 使用共用 `fit_minimum_crop`：先取得裁到图内的半开区间，再扩到所需最小宽高，通过向图内平移保持完整尺寸和已有窗口。奇数尺寸直接按完整宽高计算，不使用两倍半宽而丢失一个像素。图像小于最小尺寸则拒绝 ROI、回全图；扩张后的最大面积比例检查继续生效。启用 G4 时，即使附加 margin=0，也执行最终尺寸和面积校验。

`round7_regressions` 包含原九个断言，另覆盖真实 FrameProcessor 的重复/乱序/正常恢复，实际 prepare/refine 成功的 absolute/normalized 合成 OpenVINO 模型（宽高取整、奇数窗口及边缘裁剪），以及 G3/G4 四边四角、奇数最小尺寸、零/非零余量、图像过小和面积超限。合成模型只验证软件坐标契约，不代表已有真实局部定位权重或精度验证。
