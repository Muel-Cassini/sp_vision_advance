# 配置、启用与回退

## 运行前区分三条路径

| 模式 | pipeline.profile | predictive_roi.enabled | 行为 |
| --- | --- | --- | --- |
| U | upstream_reference | false | 原参考检测/Tracker/Aimer 策略，用于对照 |
| C | corrected_baseline | false | 受检时间/观测/提交链，固定输入全图 |
| R | corrected_baseline | true | 与 C 相同的受检链，按预测裁剪；触发条件时回全图 |

原 configs/sentry.yaml 默认仍可走 U，不会因为本仓库存在 ROI 代码就自动开启它。主要 corrected 编排入口是 src/sentry.cpp；旧 standard、uav、多线程等入口没有全部接入新链。

## U 路径异步检测

`configs/sentry.yaml` 的 `async_inference` 只作用于 U 路径（`upstream_reference`）：

```yaml
async_inference:
  enabled: true
  queue_size: 4        # 相机线程到推理线程的积压上限；满时丢旧帧
  max_frame_age_ms: 80 # 结果年龄超过该值直接丢弃，不进入跟踪
```

- 采集线程只做 `camera.read` 并入队；独立 YOLO 实例在推理线程做 `detect`；主线程继续 Decider/Tracker/Aimer/Shooter。
- 队列满丢旧帧，但当前 FIFO 返回的是队首尚未过期结果，不保证每次都是最新结果；没有结果超过 100 ms 时主动发“不控制”。满队列回调漏记 dropped、退出与异常阻塞仍需运行验收，见首轮验收表。
- 关闭该项即回到同步 U；C/R 路径当前仍同步，`async_inference` 对 corrected 不生效。V4 的异步执行器（prepare/submit/finish + `InferenceJob`）尚未接入。
- 这是流水线吞吐优化，收益取决于相机、推理、后处理和资源竞争，可能为零或使延迟上升。历史 1.3–1.8× 是假设场景估算，不作为目标机预期；使用处理有效 FPS、观测年龄和 P95/P99 实测。

旧装甲与 Steam 格式塔的 [首轮部署方案](deployment/ROUND1_LEGACY_GESTALT.md) 计划采用最新 1 帧等待区、初始 1 个在途请求和推理前后截止时间检查。该计划没有改变当前 U 的默认配置，也没有新增可用的 C/R async 开关。

## 检测后端与模型资产

当前同步 checked 路径支持 OpenVINO 的 YOLOv5 和 YOLO11 四关键点分支，第一阶段固定 640×640 输入。现有权重的实际输出分别为 [1,25200,22] 与 [1,50,8400]；二者解码/类别布局不同，不互换解析器。YOLOv8 和旧多线程入口未完成相同的预测 ROI 接入，启动能力检查会拒绝不兼容组合。

现有 assets/ 权重用于原装甲兼容链验证；没有新点阵屏模型。输出解析、关键点顺序、显式物点 ID、类别映射和三维物点必须一起对照。当前受检四点适配支持 ID 0..3，不能仅因有 physical_points 容器就宣称支持任意多点。

## 从自己的完整设备配置开始

```bash
mkdir -p configs/local
cp configs/sentry.yaml configs/local/sentry.yaml
```

先核实相机型号、帧尺寸、内外参、CAN/USB 相机、ROS2/sp_msgs、模型路径和 CPU/GPU 设备。configs/standard3.yaml 等为上游示例，不能当作本队标定。

U 明确关闭新 ROI：

```yaml
pipeline:
  profile: upstream_reference
predictive_roi:
  enabled: false
```

完成时序、几何、模型和阈值核验后，先跑 C，再只改变 ROI 开关比较 R：

```yaml
pipeline:
  profile: corrected_baseline
predictive_roi:
  enabled: false  # C；仅在具备资格后改为 true 比较 R
```

这两个片段是完整配置中的模式差异，不是可单独启动的配置文件。corrected 还要求完整 frame_policy、association、几何目录、初始化模型以及时间依据；详细字段与 YAML 实例见 [既有配置契约](predictive_roi/CONFIGURATION.md)。configs/predictive_roi.review.yaml 是历史讨论模板，含故意留空的必填资产/阈值，不能直接当设备配置启动。

## 不能省略的依据

- 相机 SDK 返回时刻和 CAN 接收时刻不自动等于曝光/IMU 采样时刻。时间偏移、误差界与 evidence_key 必须有本机测量依据；不使用固定 -1ms 或 Aimer 延时冒充标定。
- 几何目录绑定权重、关键点定义、类别映射、物点 ID、实物点和安装模型。新点阵屏结构未知时保持 definitions/model_rules 为空，允许检测采样，不虚构 PnP 或 ROI 资格。
- 半径、P0、NIS 概率、重投影限、深度限、观测年龄及 ROI 边界值必须记录来源。测试夹具里的 synthetic 数值只验证软件，不能照搬实车。
- 保持 C/R 的模型权重、时间策略、PnP、Q/R、定位和关联完全相同，只改变检测视图。

## 回退条件与独立开关

R 无有效先验、过期、失锁、投影/裁剪失败时回全图；global_search_interval_ms 控制周期全图，recover_after_miss_ms 与先验年龄等按真实时间判断。每帧全图替代 ROI，主检测不重复执行。ROI 关闭回 C；profile 改回 upstream_reference 才回 U。

G4 默认关闭：uncertainty_roi.enabled、input_schedule.enabled、local_keypoint_model.enabled、measurement_noise.calibrated_noise_enabled。真实模型、实际张量和解码、预热、独立误差资产或额外预算缺失时不能开启；320 档不能只改 resize。没有完整联合误差模型时只提供保守边界，不声称概率覆盖。

roi_samples.enabled 默认 false。启用时声明独立拍摄场次、数据划分、输出目录及磁盘/事件/内存/帧数上限；原图与漏检/低置信度/冲突/失锁片段都可采集。先按拍摄场次划分再裁剪增强，预测/高置信度输出不是真值。采样目录不要提交 Git。

日志/回放接口和字段见 [回放与采样](predictive_roi/REPLAY_AND_SAMPLING.md)。图像年龄、调度模式、回退、真实观测时间、变换、噪声与阶段耗时应按验证域分别分析；没有真实硬件测量时不填 P95/P99。
