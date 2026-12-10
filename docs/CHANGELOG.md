# 变更记录

本文件记录会影响部署、验证或后续排期的变更。历史实现细节仍在 `docs/predictive_roi/` 与 `deliverables/predictive_roi/`，这里只保留“改了什么、验证到哪、下一步是什么”。

---

## 2026-12-10 — 旧装甲首轮部署、Steam 格式塔交接与发布同步

- 新增完整部署方案、验收/实验矩阵、跨电脑接手指令与场次清单模板。
- 首轮固定旧装甲权重和 640 输入，聚焦预测 ROI、时间对齐及最新帧异步；附加网络/G4/多摄/MPC 改造另开实验。
- 明确 Steam 包与候选桥的版本兼容、同帧图像/姿态/时基、Windows 同机与独立视觉机跨机两种拓扑。
- 明确格式塔桥、无硬件依赖仿真入口和 C/R 异步尚未实现；用旧板资产即可推进开发。
- 更新 132 项软件测试口径，修正文档中将 FIFO 等同最新结果、将旧 yaw 搜索提速套给 C/R 等表述；撤回无目标机依据的固定收益预期。
- 保留远端手动上传的根目录历史分析文件，新的分析入口位于 docs/analysis；保护本地已有 3 个提交的内容。
- 本次不修改算法函数体；真实检查与发布映射见 [验证记录](validation/2026-12-10.md)。本文件 12 月 9 日短 SHA 是原本地源提交，发布映射见该记录。
- 首次发布 CI 暴露干净恢复缺少旧队列文件；补入与冻结 SHA256 一致的历史版本（覆盖条目 53→54），增加覆盖完整性与空目录恢复校验，不改历史 snapshot_id 或算法期望值。

---

## 2026-12-09 — U 路径接入异步检测；补充上游复查与效果评估

**相关提交**

- `a125169` U 路径接入异步检测：独立 YOLO 线程、有界队列与结果年龄门控
- `f2a210a` 补充上游自瞄链路复查、异步推理定位与 V4 效果评估

### 改了什么

| 文件 | 变更 |
| --- | --- |
| `tasks/auto_aim/multithread/async_detector.{hpp,cpp}` | 新增 `AsyncDetector`：采集线程 → 有界队列 → 独立 YOLO 推理线程 → 主线程跟踪/决策 |
| `src/sentry.cpp` | U 路径（`upstream_reference`）接入异步检测；C/R 路径保持同步 |
| `configs/sentry.yaml` | 新增 `async_inference`，默认 `enabled: true`，`queue_size: 4`，`max_frame_age_ms: 80` |
| `tools/thread_safe_queue.hpp` | `push` 改为按值 + `std::move`，减少一次图像拷贝 |
| `tests/predictive_roi/implementation/integration/CMakeLists.txt` | 新增 `async_detector_compile` 编译验收 |
| `README.md`、`docs/RUNTIME.md`、`docs/ARCHITECTURE.md`、`docs/HANDOFF.md`、`docs/NEXT_STEPS.md` | 补充异步行为、配置与边界 |

行为要点：

- 推理线程只持有自己的 `YOLO`，不触碰 `Tracker`/`EKF`；主线程只做 Decider、Tracker、Aimer、Shooter、CAN/ROS。
- 队列满时丢旧帧；结果年龄超过 `max_frame_age_ms` 直接丢弃；100 ms 无结果主动发“不控制”。
- 第二个模型加载失败时自动回退同步 U，不因异步优化让整机起不来。
- 每秒打印 `fps / dropped`，上车即可量收益。
- 关闭方式：`async_inference.enabled: false`。

### 验证到哪

- `sentry_entry_compile`：通过（实际入口翻译单元）。
- `async_detector_compile`：通过（异步检测 TU）。
- CTest：**132 项注册、131 Passed、1 Skipped、0 Failed**；跳过项仍是完整 U/C 录制场次行为回归。
- **未做**：目标硬件、实车、真实相机 FPS、命中率对比。当前没有实测加速比。

### 为什么异步推理重要

它不是“让推理变快”，而是把串行的 `D（检测）+ T（跟踪/决策）` 变成流水线，稳态周期从 `D + T` 变成 `max(D, T)`：

```text
T_sync  = max(C, D + T)
T_async = max(C, D, T)
S       = max(C, D + T) / max(C, D, T)
```

相机不是瓶颈时：

```text
S = (D + T) / max(D, T) = 1 + min(D, T) / max(D, T)
```

- `D ≈ T` 时接近 **2×**，这是“100%”的来源；
- `D=10, T=5` 时约 **1.5×**；
- 相机实际只有 60 fps（`C=16.7 ms`）时，`S → 1`，异步几乎无收益；
- 对自瞄而言，FPS 影响击杀时间，**不降低单帧延迟**；队列/年龄门控是必须的，否则只是“更快地处理旧帧”。

12 月 10 日修订：历史 1.3–1.8× 仅为假设场景，不作为本硬件预期。必须按相机、推理、后处理与队列实测；公式不能直接给出整车速度或命中率收益。

### 边界

- 只接了 **U 路径**；V4 的 C/R（`corrected_baseline`）仍同步，异步执行器未接。
- C/R 部署仍缺新装甲 `require_confirmed` 几何、时间标定、重投影阈值；没有这些资产，启动会被拒。
- U 路径多加载一个 YOLO 实例（主线程一个、推理线程一个），实际内存/设备资源增量需测量；不能仅按实例数认定为 2 倍。

### 未完成

- C/R 的 `prepare → submit → finish` 异步执行器（可先用已核验旧板资产开发与验收）。
- 上游其他高价值模块的落地与实测，见 [同济上游未完全检查清单](analysis/2026-12-09_upstream_backlog.md)。
