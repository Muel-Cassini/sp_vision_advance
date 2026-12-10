# 构建与测试

## Apple Silicon macOS：本机已验证的离线算法测试

```bash
git clone https://github.com/Muel-Cassini/sp_vision_advance.git
cd sp_vision_advance
python3 dev/dependencies/install_macos.py
python3 dev/predictive_roi/prepare_frozen_baseline.py
python3 dev/dependencies/run.py cmake -S tests/predictive_roi -B build/roi -G Ninja
python3 dev/dependencies/run.py cmake --build build/roi --parallel 4
python3 dev/dependencies/run.py ctest --test-dir build/roi --output-on-failure -j 4
```

已有 .deps/env 时不用重复安装。锁与安装器只适用于 macOS ARM64，不要在 Linux/Intel Mac 上使用该锁。依赖版本和锁文件见 [原依赖记录](../dev/dependencies/README.md)。OpenVINO CPU 需要正常的本机 JIT 执行权限；受限代理环境报 Xbyak err=11 时，使用获准的原生执行环境，不更换成假后端。

恢复脚本不修改生产源码或历史清单，也不从当前 HEAD 猜测旧框架。它核验发布夹具、历史 SHA256 和 7 份冻结参考文档，恢复到忽略的 build/predictive_roi/m00-frozen。同时创建旧配置测试需要的 build/implementation-m00 临时目录。该目录是历史输入夹具，不是上传开发者的整个 build 缓存。覆盖现有改动所需的 54 份历史小文件在 overlay 中；未来修改其他冻结文件时需补入哈希匹配的旧文件。完整性检查会主动拒绝缺少覆盖的改动。

聚焦本次修补：

```bash
python3 dev/dependencies/run.py ctest --test-dir build/roi -R '^round7_regressions$' -V --output-on-failure
```

12 月 9 日中央注册 132 项：131 通过、1 跳过，包含新增 async_detector_compile；round7 为 176 个断言。跳过的 roi_behavior_g3_baseline_profile_regression 缺完整锁定场次的 U/C 行为回归，不能写成全项目全部验收完成。多个 CTest ID 可以映射同一测试程序，测试数量不等于独立场景或准确率。最新发布复核见 [12 月 10 日记录](validation/2026-12-10.md)。

## Linux：算法测试与整车分开

Steam 格式塔接入的 OS/同机或跨机分支、待实现的独立目标与接口验收见 [首轮部署方案](deployment/ROUND1_LEGACY_GESTALT.md)。本节的整车 sentry 命令不是格式塔启动命令。

具备 C++17、CMake/Ninja、OpenCV、Eigen、fmt、spdlog、yaml-cpp、nlohmann-json 与 OpenVINO 2024.6 Runtime/开发文件后，可按自己的前缀执行：

```bash
python3 dev/predictive_roi/prepare_frozen_baseline.py
cmake -S tests/predictive_roi -B build/roi -G Ninja
cmake --build build/roi --parallel 4
ctest --test-dir build/roi --output-on-failure -j 4
```

CMake 查找不到库时给 CMAKE_PREFIX_PATH/实际 OpenVINO_DIR，而不是修改模型或伪造头。以上是同一独立测试工程的入口；本次发布未在目标 Linux 上实际执行，不能把 macOS 结果当作 Linux 结果。

整车另需对应架构的海康/迈德威视 SDK、SocketCAN、设备权限；同步 sentry 还需 ROS2 与 sp_msgs。原工程写有 /opt/intel/openvino_2024.6.0 的部署路径，请在目标机核实。完整源树构建入口：

```bash
cmake -S . -B build/vehicle -DCMAKE_BUILD_TYPE=Release
cmake --build build/vehicle --target sentry --parallel 4
```

sentry 目标仅在根 CMake 找到所需 ROS2 环境时创建。实际入口：

```bash
./build/vehicle/sentry configs/local/sentry.yaml
```

运行前按 [配置文档](RUNTIME.md) 准备真实设备/模型/标定。示例命令没有在本次发布中连接或控制机器人。macOS 只通过真实 sentry.cpp 编译对象检查，未链接运行完整整车。

## 发布完整性与 CI

```bash
python3 dev/predictive_roi/verify_handoff.py
python3 dev/predictive_roi/verify_handoff.py --fresh-restore
python3 dev/predictive_roi/verify_handoff.py --verify-import
```

第一条验证新交接文档链接、冻结夹具和干净检出所需的历史覆盖。第二条额外在空临时目录恢复，不复用已有 build 缓存，CI 使用此模式。第三条另核对首发导入源码与 SOURCE_PROVENANCE.json；后续算法 PR 改变代码时不要求仍等于首发快照。source-integrity 使用标准库，不宣称跑过 C++、模型、录像或硬件验收。

历史 dev/predictive_roi/package_integration.py 用于从冻结工作树重建旧模块补丁；当前协作直接提交源码/PR，不需要重复应用这些补丁。
