# 离线回放与采样入口

几何和初始化的完整配置格式见 [CONFIGURATION.md](CONFIGURATION.md)。

`evaluation::ReplayRunner::run(ExperimentSpec)` 接受 YAML 录制清单。每次调用重新创建 YOLO、Solver、Tracker、Aimer、Shooter、Decider 和 FrameProcessor，U/C/R 不共享历史。可选路径为 upstream、corrected_full、corrected_roi；其他条件扩展需单独声明比较，当前入口明确拒绝。

```yaml
domain: synthetic  # 真实录像逐帧导出则写 recorded_video
config_path: config.yaml  # 相对清单目录；模型路径依运行配置
bullet_speed: 25
frames:
  - stream_epoch: 1
    frame_id: 1
    image: frame001.png
    sdk_return_ns: 1016000000  # steady_clock 轴，非墙钟时间
    calibration_key: standard3
    q_wxyz: [1, 0, 0, 0]  # 本帧图像时刻的姿态，真实数据需有对齐来源
```

在 C++ 调用方设置 `ExperimentSpec.recording_manifest`、对应 domain/path 和锁定资产键，再调用 `run`，用 `serialize_report` 输出 JSON。空白图仍执行真实模型推理；它只验证入口，不证明发现率或 ROI 精度。非空真实布局张量到正式初始化和测量更新由 `dec04_nonempty_commit` 独立验证。

缺图、重复、乱序或非法四元数计入 rejected_frames；实验域不符、帧标定与锁定规格不符以及资产不符显式抛出异常。相机/IMU 偏移或残余误差缺失不会被姿态存在自动升级为 verified。无标签与无硬件测量时，对应指标保持 null。

可复现的合成回放验收：

```sh
python3 dev/dependencies/run.py cmake -S tests/predictive_roi -B build/current-review -G Ninja
python3 dev/dependencies/run.py cmake --build build/current-review -j 6
python3 dev/dependencies/run.py ctest --test-dir build/current-review -R 'dec04_(replay_runtime|nonempty_commit|runtime_logging|sample_clip)' --output-on-failure
```

采样通过 RuntimeConfig.samples/session 配置，`FrameProcessor::prepare_assets` 建立采集器，`process` 缓存当前原图与真实 DebugRecord，`flush_samples` 在调用方选择的时机落盘；sentry 在发送命令后执行 flush。日志随事件元数据保存为 JSON，前后片段共用 event_key。图像和 JSON 共同计入磁盘上限，缓存按原图及元数据字节和帧数限制。未测的细分阶段耗时保留 null，detection_total 记录实际检测总耗时。禁用采样不产生文件。

采样不是标注，保存的 annotation 恒为 unannotated。max_events 同时限制待写与已写事件；重启恢复本会话已完成样本的预算。已有同名图像或元数据创建失败并计入丢弃，不覆盖；预算不足的样本丢弃。缺真实录像、标签、标定和目标设备时，不将合成结果升级成现场通过。
