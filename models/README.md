# models — 模型参数单一事实源

`aircraft-model.json` 是整机六自由度仿真全部物理参数的**唯一权威来源**。任何参数修改只改这里，然后运行：

```bash
python tools/sync-params.py            # 重新生成仿真参数文件
python tools/sync-params.py --check    # 校验仿真参数文件与 JSON 无漂移
```

生成物：`simulations/vector-thrust-lab/src/core/parameters.mjs`（**禁止手工编辑**）。

## 约定

- **单位**：内部统一 SI（m、kg、s、N、rad）；`unit` 字段为人读标注
- **角度**：一律弧度（如 `dMax = 0.4363 rad = 25°`）
- **坐标系**：NED 惯性系；机体系 x 前 / y 右 / z 下（详见 `docs/04-数学建模/MOD-002`）

## 参数来源状态（source / status）

| 状态 | 含义 |
|---|---|
| `MODEL-DEFAULT` | 模型默认值，不能当作实测值；各类数量由 `--check` 统计 |
| `ASSUMED` | 有明确理由的工程假设，理由记录在假设日志 |
| `ESTIMATED` | 由计算/估算得出，计算过程可追溯 |
| `DATASHEET` | 来自供应商数据表，需登记参考资料编号 |
| `BENCH-TESTED` | 台架试验标定，需关联试验记录 |
| `FLIGHT-IDENTIFIED` | 飞行数据系统辨识，需关联数据处理记录 |

`confidence`（low/medium/high）只表达主观置信度，不代替测量。`status` 是参数集的整体状态，逐项统计以 `source` 为准。

- `DATASHEET`、`BENCH-TESTED`、`FLIGHT-IDENTIFIED` 要填 `evidence`（仓库内已有文件的相对路径）和 `appliesTo`（适用构型或版本）。
- 两类实测参数还要填 `measuredOn`（YYYY-MM-DD）及 `uncertainty`（非负、与参数同单位的绝对不确定度，统计定义写在依据文件里）。未知时不填零，也不升级来源等级。
- 同步工具检查格式和文件存在性，不判断材料是否充分。更新来源时同步 `docs/registers/参数数据手册.md`。
