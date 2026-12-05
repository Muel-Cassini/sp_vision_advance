# V4 全方案测试验收矩阵：主链路、事务、ROI与有条件扩展

下表 53 个测试与 behavior_cases.hpp / pending_cases.cmake 同名。
**当前全为待实现行为契约，CTest 必须显示 Skipped。** 接口编译不证明任何一项行为正确。

| ID | 前置 | 输入与必须满足的条件 |
| --- | --- | --- |
| g0_model_candidate_bounds | 无 | 0/2/3/4 块模型；合法数量不越界，非法数量拒绝；2块在 ASan/UBSan 下无错误 |
| g0_named_state_rotation_symmetry | 无 | 独立改半径与角速度；半径不改变速度档位，正负等幅角速度档位相同，方向符号保留 |
| g0_initialization_snapshot_value | 无 | 默认/测试 Target 不导出有效先验；真实初始化才导出；修改快照数值不改变正式 x/P/时间/计数 |
| g0_prior_innovation_statistics | 无 | 独立已知 r/H/P/R 算例；核对先验 S/NIS，4维95%阈值约9.487729；坏矩阵拒绝；无真值不报NEES |
| g0_pnp_failure_and_ambiguity | G0几何接口 | 求解失败/NaN/负深度/退化/近正视平面双解；带原因拒绝，多解不当作独立观测，不先用 prior 拟合再重复融合 |
| g0_shared_propagation_equivalence | G0状态接口 | dt=0/多种正间隔/负间隔；正式预测适配与纯原语一致，拒绝负值，前哨站规则同源且查询不改收敛计数 |
| g0_geometry_definition_binding | 几何接口 | 已知旧四点夹具与已确认虚构屏夹具分别绑定权重/点义/类别映射/物理ID；任一不匹配拒绝；legacy策略仅限已声明旧数据实验，不能授权部署或未知新屏 |
| g0_geometry_unknown_detection_only | 几何接口 | 正常时刻/姿态但几何未确认，检测/采样仍可执行；PnP调用数和测量提交数为0，不初始化/不置found，禁止默认旧尺寸/零倾角 |
| g0_pnp_image_evidence_only | G0几何接口 | 同一组真实原图点、标定、几何和定位策略不受ROI模式标签影响；不以先验拟合伪观测，不再接像素域第二次更新；拒绝以框四角/预测补点代替物点 |
| g1_latest_frame_delivery | G1帧交付接口 | 连发1/2/3未消费，取到3；替换统计正确，帧和SDK内存生命周期独立；保留 U 原行为 |
| g1_imu_history_bounded_query | G1历史接口 | 同时间重复查询不消费样本；重复/乱序/无包围/超时受限；相机丢帧不删除IMU历史 |
| g1_time_mapping_signs | G1时间接口 | camera_rx=100ms,dc=8ms,di=3ms → image92/query95；已映射曝光不再减dc；未知证据不升格verified |
| g1_eligibility_epoch_and_age | G1时间接口 | 缺姿态可检测但不得更新/裁剪；重复乱序/超龄跳过；流重启相同帧号不混旧结果，标定变化清理先验 |
| g2_one_to_one_association | G0+G1 | 两观测竞争一块模型、同观测两个PnP解：最多取一；合法多装甲不被误当重复；决策不写正式状态 |
| g2_same_class_two_vehicles | G0+G1 | 同颜色/号码/尺寸的两辆车，几何与创新不兼容者拒绝，不能同时把两车观测写进一个目标 |
| g2_class_geometry_compatibility | G0+G1 | 低类别确定性但几何兼容保留证据；尺寸/物点/身份不兼容拒绝，不把跟踪预测当类别真值 |
| g2_rejection_does_not_refresh_age | G2关联 | 有检测但被PnP/关联/NIS拒绝，及接受关联后提交失败；均不续期 last_accepted；空观测照常漏检 |
| g2_atomic_commit_single_prediction | G2提交 | 多个候选中数值失败不得部分测量写回；可提交已验证预测先验；已有目标每帧一次预测/一次track，初始化可零预测 |
| g2_geometry_revision_invalidates_prior | G0+G1 | 点义/尺寸/刚体坐标/安装模型/目录版本改变：查询只报告失效且无写回；正式处理清理不兼容目标，空目标传控制；合法新PnP重初始化换代次，不能只改旧快照标签 |
| g3_transform_roundtrip | C | 非零原点、奇数宽高、四侧padding；双精度点往返误差<=1e-6px，整数框按声明舍入<=1px；norm按原图，禁止二次恢复 |
| g3_invalid_roi_fallback | C | 越界/空/极小/过大区域及非法投影：合法扩展或全图，禁止非法Rect；推理前可改全图但总预算一次 |
| g3_known_gimbal_rotation | C | 固定目标、已知内外参和yaw/pitch；与独立几何参考比对，不用被测函数自证，无重复像素转动补偿 |
| g3_snapshot_query_no_mutation | C | 多次查询不同时间，正式状态/协方差/时间/状态机均不变；随后 track 与无查询对照一致 |
| g3_baseline_profile_regression | C | U保持原路径；C ROI=false 保留修复/时间/关联；R↔C只变视图；U+ROI=true启动拒绝，非支持后端不静默降级 |
| g3_miss_switch_stale_reacquire | C | 2/3/4块旋转切换→短漏检→先验过期→重捕获；联合覆盖、按秒扩张/全图、真实接受才续期、新模型换代次 |
| g3_periodic_search_single_inference | C | 不同帧率越过全局搜索间隔；全图替代该帧ROI，不追加第二次推理；结果失败不重复track |
| g3_refinement_evidence_identity | C | v5/v11对应输出、过滤重排、角点修正；按ID连接最终几何/类别/原始角点，不能按列表位置；框/中心/norm一致 |
| g3_bounded_sample_collection | C | 禁用不写盘；启用含原图及失败前后片段，字节/事件/缓存有上限，预测和高置信度输出不标成真值 |
| g3_support_region_feature_independence | C | 合成物点位于已知固定外形内部，ROI支撑点与PnP点不同但同坐标/版本；候选联合包围支撑区域；PnP合法而缺支撑点时仍全图跟踪；禁止固定4个投影索引假设 |
| g3_unknown_geometry_full_search | C | 当前目标的物点/安装模型未知或prior不兼容：原因明确、全图且总推理<=1；不生成伪PnP/续期；仅缺ROI支撑区域另由g3_missing_support_pnp_continues验收 |
| g3_refinement_feature_compatibility | C | detector_only 不调用灯条提取；legacy_lightbar 仅匹配旧定义/后端时允许，未知/不兼容启动拒绝；C/R策略相同，v11真实点序仍核对，原U不改 |
| g3_display_content_not_geometry | C | 已知合成固定屏在同姿态切换亮点内容/质心/外接框：物理定义/ROI支撑区域不随之改尺度；缺点/错对应明确拒绝且正常漏检/恢复，不用预测补点；不冒充真实屏成像验证 |
| g0_initialization_model_provenance | G0几何/初始化 | 合法真实PnP、物点/安装模型、armor_count、radius和P0均有依据才构建11维初值；未知量拒绝；保存来源帧/标定/几何，不从查询配置补写 |
| g1_skipped_frame_feedback | G1帧资格 | 坏姿态/重复/乱序/超龄不调用Tracker时仍返回当前FrameKey及零提交反馈；不得沿用上一帧found/命令/观测时间 |
| g2_duplicate_commit_rejected | G2提交 | 同一帧/接受批次提交两次，第二次拒绝且x/P/账本/计数/观测时间不变；候选更新结果不能直接当正式回执 |
| g2_stale_transaction_rejected | G2提交 | 旧revision、代次、源时刻、标定或几何版本不匹配均拒绝；reset/初始化/预测/测量互斥且每帧至多一次正式写入 |
| g2_initialization_single_consumption | G2初始化 | 初始化消费的observation_id在回执仅出现一次；本帧不再进入更新；预测查询不能产生初始化候选或刷新状态 |
| g2_unknown_candidate_isolation | G2关联 | 合法旧目标与未知几何的另一检测同时出现：仅拒绝未知检测，合法目标正常更新；只有prior自身不兼容才清理 |
| g3_missing_support_pnp_continues | C | 物点/安装模型合法但ROI支撑区域缺失：全图一次检测，PnP/关联/提交照常；成功真实提交必须续期，与未知物点拒绝明确区分 |
| g3_control_frame_age_binding | C | 控制输入帧/代次/资产/状态时刻不一致或坏姿态均拒绝；短漏检仅按显式策略和真实观测年龄输出，Shooter之后不能绕过许可 |
| g3_frame_processor_single_path | C | 逐帧编排只走一条C/R路径；不叠加原track；全图/ROI相同PnP/Q/R/定位/关联；主相机<=1推理、<=1跟踪、<=1正式提交，辅助相机另计 |
| g3_sample_buffer_budget | C | 磁盘字节/事件/内存字节/帧数均受限；原图+失败前后片段按场次记录；溢出明确统计丢帧/事件，禁用不写盘 |
| g3_aimer_copy_no_tracker_mutation | C | 调用原Aimer的未来预测与迭代前后，正式x/P/时刻/账本/观测年龄不变；命中预测不能作为当前ROI来源 |
| g4_uncertainty_floor_and_missing_errors | G3+误差依据 | 小P仍保留模型偏差下限，装甲切换/漏检保守恢复；缺姿态/时间误差不填零，无联合模型时probability_coverage_supported=false |
| g4_uncertainty_jacobian_reference | G3+合成真值 | 状态/姿态/时间扰动与独立数值投影对照；检查像素协方差有限/半正定及边界，未标定相关性时不宣称覆盖率 |
| g4_resolution_missing_assets_disabled | G3+兼容模型 | 缺实际张量/解码/语义兼容档位或未预热实例时拒绝启用；默认固定640，不用只改resize伪装320支持 |
| g4_resolution_tensor_decoder_shapes | G4模型池 | 独立核对每档真实输入/输出张量及v5/v11解码假设；逐帧不reshape/compile，旧帧绑定自己的variant和变换 |
| g4_resolution_joint_pixels_hysteresis | G4模型池 | ROI扩张后重算最小特征网络像素；不使用本帧未来检测质量；保持时间/滞回按真实时间，记录切档峰值并保留全图兼容档位 |
| g4_noise_legacy_and_calibration_gate | 独立误差标注 | 默认R逐项与原几何模型一致；无兼容独立误差资产只记录质量/明确回退，confidence不当方差，标定按权重/点义/尺寸匹配 |
| g4_session_split_and_manifest | 独立拍摄场次 | 原图/相邻帧/扰动ROI及增强继承同一场次split；无跨集泄漏，采集默认unannotated，不以预测/高分输出作真值 |
| g4_async_frame_asset_binding | 未来异步适配 | 完成顺序乱序/流重启/配置切换/过期结果：按job自己的帧/变换/权重/几何/variant验证，拒绝用当前全局ROI或更新旧帧 |
| g4_replay_isolation_and_metric_scope | 回放资产 | U/C/R各自独立Tracker与调度/控制历史；比较锁定资产；无标签准确率/真实覆盖率为空，无硬件测量硬件P95/P99为空，软件/录像/硬件/实车分域 |
| g4_localizer_asset_and_budget_gate | G4局部模型 | 缺模型/物点定义/张量映射/预热/额外预算不可启用；保留ID及原图坐标，预算耗尽明确处理；与旧修正不隐式叠加，额外推理单列且G3为0 |

## 数值/硬件/数据验收分开报告

数值测试用已知状态、独立投影/统计计算与可控检测输出；不依赖网络随机检出证明关联正确。
ASan/UBSan 用于真实修复代码，不只对重写的安全示例通过测试。

时间与图像年龄测试先用可控时钟验证语义，再到设备上测偏移/抖动；合成成功不代替同步验证。
PnP 多解测试检查合理解被保留及拒绝结果明确，不能用同一跟踪先验同时造真值和证明正确。

回放使用独立的 U/C/R 状态实例、相同视频/姿态/模型和初始化规则；不能同一帧对一个 Tracker 更新两遍。
C↔R 按拍摄场次统计首次发现、漏检段、恢复时间、目标切换/错误关联和观测年龄。
有独立标签才评估检出率、角点误差和 ROI 真正包含率；无标签只报相对全图检出的保留比例。

目标硬件另测预处理/推理/PnP/关联/提交耗时、图像到输出年龄P50/P95/P99、内存峰值。
当前没有绝对毫秒、精度或实车通过阈值，需根据实际设备/标注/控制要求填写；不能借本机接口编译代替。

## 点阵屏专项的验证范围

本机接口编译只检查类型/签名，不运行以上53项行为。已知旧资产可验证兼容链路；
虚构屏夹具只验证算法面对已知几何或未知输入的处理，不能当作新赛季结构事实。

取得样机/图纸后，先核实固定外框/标记/点位编号、物理尺寸、关键点标签及安装模型，
再采固定姿态切内容、不同曝光/亮度/刷新阶段和不同距离/视角/遮挡的原图。
有独立物点标签才报告定位误差；真实刷新/PWM/扫描与曝光耦合不由合成缺点测试代替。
回放先锁定同一权重、物点、定位策略与PnP后端，再比较C/R；新屏资产未知时不出新屏性能结论。

G4输入档位/误差边界/噪声/数据/回放已有待实现规格，不表示对应算法已实现或资产已具备。
局部关键点新模型已有接口/预算验收声明，仍需独立训练资产；没有模型时不能宣称定位有效。
像素域后端已暂缓；若以后重启研究，另以相同真实点输入对照修复后的PnP，不能与ROI收益混算。
