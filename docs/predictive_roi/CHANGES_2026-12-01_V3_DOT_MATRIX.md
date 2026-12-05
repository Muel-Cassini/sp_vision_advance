# 2026-12-01 V3 调整记录：保留 PnP，点阵屏结构待确认

## 本次范围和决定

依据本轮讨论：新赛季拟改点阵屏，但外框、角标、常亮点、点位编号、实际尺寸、安装几何和刷新方式尚未确认。
继续保留 **真实观测 → PnP → 一对一关联/创新门控 → EKF → 原 Aimer/Shooter** 主链路。
本次仅修改数据结构、函数声明、契约注释、配置审阅样例和文档；没有新算法函数体或运行接入。

像素域 EKF/MAP 暂缓，没有本轮启用开关，不作为预测 ROI 的依赖。
战队传统灯条像素观测实现只提供方法参考，不能证明新屏已适配或一定优于完善的 PnP。
目前没有新屏模型/数据、真实刷新测量或精度、延迟、命中率改善结论。

## 相对 V2 的关键变化

| V2 的表达或隐含假设 | V3 框架 | 理由 |
| --- | --- | --- |
| ArmorGeometry 固定四角点、默认零倾角 | 通用物理点 ID/坐标、安装倾角可缺省、显式证据状态 | 未知值不能悄悄成为旧尺寸或零倾角 |
| ROI 直接复用检测四角定义 | PnP 物点与固定 ROI 支撑区域分开 | 内部定位点与目标整体搜索范围可能不同 |
| roi_geometry 看起来适用于所有装甲 | legacy_reference_geometry 只导出旧常数参考 | 明确旧代码资产与新屏事实的区别 |
| 新路径笼统保留传统角点修正 | detector_only / legacy_lightbar 显式选择与兼容性检查 | 点阵屏不能自动套灯条提取和旧阈值 |
| 批次只有点定义字符串，ObservationBatch 未携带它 | 网络/原图/观测批次保留权重与点定义，类别映射另保留 | 过滤/恢复后仍能解析几何，不能只按四点数量猜语义 |
| 先验主要检查时间、标定和代次 | 加入来源几何及目录版本检查 | 模型/尺寸/点义变化后不得沿用旧状态 |
| 直接角点更新列为一般 G4 后续 | 明确暂缓、另行决定、无本轮接口/开关 | 优先验证 PnP 与 ROI，各项收益分别归因 |
| 24 项行为规格 | 32 项待实现规格 | 增加未知几何、资产失效、支撑区域、修正隔离和内容变化测试 |

## 几何资产契约

新增 [core/geometry.hpp](../../tasks/auto_aim/core/geometry.hpp)：

- GeometryEvidence：unconfirmed / legacy_reference / confirmed。
- GeometryContext：默认 require_confirmed + deployment；旧参考实验另声明用途和数据集。
- ArmorGeometry：PnP 物点、ROI 支撑区域、可缺省倾角、权重/点义/类别映射、刚体坐标、目标模型和证据版本。
- evaluate_geometry_readiness / validate_geometry_catalog：仅声明，分别给出 PnP/预测投影资格和配置错误。

confirmed 仅表示证据状态，还须兼容当前整车模型及安装姿态假设；不能借此宣称支持任意新结构。
现有 YOLOv5/YOLO11 仍输出四点。通用点表和 ImageFeaturePoint 只建立契约，多点模型、解码、
部分点求解均未实现。物理点不能由检测框四角、图案质心或预测点代替。

PnP 与 ROI 支撑点可以不同，但必须处在同一刚体坐标系和几何版本。
固定外框/常亮标记/可编号点阵只是候选观测方式，不预先选择任何一种作为新屏事实。

## 每帧依赖和拒绝行为

```mermaid
flowchart TD
    F[图像与时间/姿态资格] --> D[一次检测并恢复原图坐标]
    A[权重/点定义/几何目录] --> G[解析物理对应与安装模型]
    D --> G
    G -->|合法| P[PnP 候选]
    P --> T[同先验关联/门控与一次正式提交]
    T --> C[原控制分支]
    T --> S[已提交状态的只读快照]
    A --> R[几何/时间/先验资格检查]
    S --> R
    R -->|通过| V[预测到下一帧图像时刻并投影固定支撑区域]
    V --> D
    R -->|不通过| W[下一帧全图搜索]
    W --> D
    G -->|未知/不兼容| X[保留检测证据和采样，不生成测量更新]
```

循环中的“下一帧”由 FrameKey 和图像时刻绑定，不允许把本帧更新提前用于本帧 ROI。
上图不表示坏姿态能进入 PnP；时间许可和几何许可必须同时成立。

| 情况 | 预期行为 |
| --- | --- |
| 没有确认的新屏几何 | 全图检测/采样，PnP 调用和测量提交为零，不初始化或置 found |
| 有合法 PnP 几何/安装模型，缺 ROI 支撑区域 | 保留 PnP 主链路，使用全图 |
| 先验和固定支撑区域均兼容，时间可靠 | 只读预测 → ROI → 一次推理 → 原图恢复 → 相同 PnP 主链路 |
| 几何/权重语义或安装模型变更 | 查询只报失效，不写状态；正式处理清理不兼容目标，合法 PnP 重捕获后换代次 |
| 仅显示内容变化 | 不直接改变物理尺寸和支撑区域；实际定位不可靠时拒绝并正常漏检/恢复 |

全图回退只改变搜索视图，不能修复缺几何或坏时间。
未知几何模式只验证检测/采样与拒绝契约，不能当作运行成功的三维自瞄。
旧权重、旧点序和旧配置匹配也不能自动证明实际图像是旧装甲；旧参考仅限已知兼容数据集。

同一帧最多一次主相机推理、一次 Tracker 调用；已有目标最多一次正式运动预测。
同一组角点不经 PnP 和像素域后端重复融合，不用预测补齐真实缺点。

## 主要声明与修改文件

| 文件/模块 | 调整职责 |
| --- | --- |
| core/geometry.hpp、frame.hpp、estimate.hpp | 几何资格与版本、通用点表、来源几何快照；时间许可不代替几何许可 |
| observation/types.hpp、association.hpp | 批次定义、真实点ID、resolve_geometry、拒绝原因、提交前目录校验 |
| solver.hpp | solve_observations_checked 显式接收 GeometryContext；旧几何只导出参考；投影固定支撑点 |
| target.hpp、tracker.hpp | 初始化保留来源模型；快照/正式处理检查几何；不兼容目标不交控制当新鲜目标 |
| roi/types.hpp、snapshot.hpp、predictor.hpp | 支撑投影与真实检测分离；当前几何上下文参与只读查询和全图回退 |
| roi/pipeline.hpp、network.hpp、transform.hpp、debug.hpp | 配置/后端点义绑定、修正策略、版本与拒绝记录；恢复不改变点义 |
| yolo.hpp、yolos/yolov5.hpp、yolos/yolo11.hpp | 声明显式定位策略；不修改原 detect/postprocess 虚函数或函数体 |
| configs/predictive_roi.review.yaml | 默认未知几何/仅检测条件，无虚构新屏资产，无像素域开关 |
| tests/predictive_roi/ | 新头文件独立编译、签名检查、32项待实现注册/验收规格 |
| README、DEPENDENCIES、PNP_REFACTOR、DETECTION_LOCALIZATION_IDENTITY、TEST_PLAN、VALIDATION | 同步依赖、实验隔离和本次验证范围 |

原算法 .cpp、原入口、原模型、原标定、原配置（审阅样例除外）和根 CMake 保持不变。
原 V2 修改记录保留为历史；此次没有重置、提交或推送。

调试记录保留 geometry_catalog_revision、geometry_use、geometry_policy、corner_refinement，
以及每个 observation_id 的 geometry_resolutions（所选定义/证据和两种几何资格）。
未知/不匹配、缺支撑区域、灯条修正不兼容分别记录为 geometry_unconfirmed、
geometry_definition_mismatch、missing_roi_support、unsupported_refinement；与时间/姿态拒绝分开。
这些是待实现的序列化字段，不是本轮已生成的运行日志。

## 配置审阅方式

以下仅表达未来加载契约，当前没有解析/运行实现。完整样例见
[predictive_roi.review.yaml](../../configs/predictive_roi.review.yaml)。

未知新屏：corrected_baseline + require_confirmed/deployment + 空几何目录 + detector_only。
ROI 默认 false；即使请求 true，缺几何时也只全图且无 PnP 更新。该模式不声称旧模型能检出新屏。

已知旧数据的兼容实验：显式选择 allow_legacy_reference + legacy_compatibility_experiment，
填写 compatibility_dataset_key，加载匹配旧权重/映射/点义/安装模型的几何目录。
只有确认旧灯条定义且后端支持时才可选 legacy_lightbar。

取得并确认新屏资产后：require_confirmed/deployment，登记实际物点、固定搜索支撑区域和模型证据。
先用 corrected_baseline + ROI=false 建立 C；通过前置验收后仅切 ROI=true 得到 R。
C/R 必须锁定相同权重、几何/点义、定位策略、时间映射、PnP、Q/R、关联与控制实现。
upstream_reference 仅保留旧路径参考；它没有这些新保护，不能用来验证新屏几何拒绝行为。

## 测试条件与本机实际结果

新增8项规格：几何绑定、未知几何仅检测、PnP真实证据单次融合、版本变更失效、
支撑区域与特征解耦、未知几何全图、灯条修正兼容性、显示内容不充当物理几何。
完整输入和验收条件见 [TEST_PLAN.md](TEST_PLAN.md)。

仓库根目录实际执行：

```bash
python3 dev/dependencies/run.py cmake -S tests/predictive_roi -B build/roi-framework-v3 -G Ninja
python3 dev/dependencies/run.py cmake --build build/roi-framework-v3 --target roi_framework_headers --parallel 2
python3 dev/dependencies/run.py ctest --test-dir build/roi-framework-v3 --output-on-failure
python3 dev/dependencies/run.py cmake --build build/dependency-probe --target sp_production_headers --parallel 2
```

结果：上述命令退出码均为0。18个标准库接口头文件分别编译，加1个契约翻译单元；
开启 -Wall/-Wextra/-Werror/-pedantic。CTest **1项接口编译通过、32项行为测试 Skipped**，
分组为 G0=9、G1=4、G2=6、G3=13；不能把其100%汇总当作33项算法验收通过。
真实 Eigen/OpenCV/OpenVINO 的8个生产头文件目标构建通过，其中7个因依赖变化重编。
保留既有 YOLOBase 缺虚析构警告，本次未擅自修改原虚函数契约。

声明/CTest注册/验收矩阵的32个ID一致，本目录14个本地文档链接存在，git diff --check通过。
修改前后SHA256核对121个受保护文件无变化；新增框架头文件未发现函数体模式。
本次相对修改前状态更新28个已有文件，新增2个文件；保留所有此前修改。
本地审阅差异与保护检查结果位于 build/review-v3/framework-review.diff 和 static-checks.json（不提交）。

本轮不重跑未改变的依赖模型推理，也不声称完整整车构建、PnP/ROI行为、屏幕成像、录像或实车已通过。
本机通用依赖与原工程 Linux/SDK/ROS2 平台边界仍见 [依赖记录](../../dev/dependencies/README.md)。

## 下一次框架检查重点

1. 几何未确认、时间不可靠、缺ROI支撑区域三类失败是否分别处理且不产生假 found。
2. PnP 物点和搜索支撑区域的分离是否合适，坐标系/几何版本能否贯穿快照、检测和提交。
3. 旧参考实验是否被明确限定，传统修正是否会误用于未知点阵屏。
4. C/R 是否只改变检测视图，像素域后端是否保持暂缓且不重复融合。
5. 样机到位后优先核实几何及曝光/刷新，再采带独立点标签的数据；不以跟踪结果作真值。
