# 模块交付模板

将此模板填写到deliverables/predictive_roi/<模块ID>/HANDOFF.md。没有执行的项目写“未执行”，不能预填通过。

## 基线和范围

- 模块ID：
- SOURCE_SNAPSHOT的snapshot_id：
- M00契约版本与已应用依赖补丁：
- 实际源码路径/分支：
- 实现了哪些函数和行为：
- 未实现/缺资产/平台未测项：

## 文件与接口

- 自有实现文件：
- 新增测试目录：
- interface.patch与必要性：
- build-integration.patch：
- 对U/C/R的影响与隔离：

## 实际验证

| 验收ID | 输入/独立参考 | 实际命令 | 退出码 | 结果与限制 |
| --- | --- | --- | --- | --- |
| 填写实际ID | 未执行 | 未执行 | 未执行 | 未执行 |

软件、合成、录像、硬件、实车分开。标明测试替身和真实依赖覆盖；附日志文件，不只引用CTest百分比。

## 集成与恢复

- 先后应用哪些依赖/补丁：
- 默认关闭与不支持资产的实际行为：
- 数值/资源/时间失败时的回退：
- 风险及最小后续验证：

## change_manifest.json格式

```json
{
  "module": "M01",
  "base_snapshot_id": "READ_SOURCE_SNAPSHOT",
  "contract_revision": "FILL_AFTER_M00_FREEZE",
  "dependencies": [],
  "files": [
    {
      "path": "tasks/auto_aim/core/estimate.cpp",
      "kind": "added",
      "before_sha256": null,
      "after_sha256": "FILL_WITH_ACTUAL_HASH"
    }
  ],
  "tests": [
    {
      "id": "g0_shared_propagation_equivalence",
      "command": null,
      "exit_code": null,
      "status": "not_run",
      "validation_domain": "synthetic"
    }
  ]
}
```

这里是格式示例，不是交付结果。新增文件before为null；修改文件必须写冻结基线的实际before hash。

