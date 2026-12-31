# UniGNC 自动改进实验

在仓库根执行。当前 Agent 负责把用户目标转成可度量任务。只给自然语言时，内置策略能识别文档统计与频谱内存。其他模块需要受信的目标文件和候选来源。工具不调用网络服务，不操作实板。自定义程序会在本机运行，Git 副本隔离的是版本与工作树，不提供操作系统沙箱。只使用审查过的本机程序、目标与代码，不把外部输入当命令。

```powershell
py -3.12 tools/rsi.py 频谱内存
py -3.12 tools/rsi.py 文档统计
py -3.12 tools/rsi.py --history
```

每轮从当前提交的独立副本测基线，提案针对唯一原文，修改后复测。比较主指标中位数，逐例检查副指标、工作量和失败集合。通过回归后，在留出种子上重新测对照与候选。拒绝时恢复上一胜者，在预算内继续。搜索轮数默认 3，每条命令默认 120 秒，总预算默认 1800 秒。只改工作树未提交的文件不进入副本。

## 接入新领域

由当前开发 Agent 在仓库 `tmp/` 下写目标 JSON。以下为接口示例，替换源码、独立测量和回归程序为该模块已经提交的文件。评测命令需要用到传入的种子。不能用相同数据仅改种子标签充当留出验证。

```json
{
  "scope": ["TandemVec_FCS/GCS/server/spectrum.py"],
  "metric": "peak_bytes", "direction": "min", "threshold": 0.03,
  "guards": {"mismatches":"equal"},
  "seeds": [17, 31, 43], "holdout": [73, 89],
  "command": ["{python}", "tools/rsi_lab/bench.py", "spectrum", "{seed}"],
  "checks": [["{python}", "-m", "pytest", "TandemVec_FCS/GCS/tests/test_spectrum.py", "-q"]],
  "variants": [{"problem":"采样间隔计算需要临时列表", "hypothesis":"对照两种初始化方式，峰值未降低则拒绝", "edits":[
    {"path":"TandemVec_FCS/GCS/server/spectrum.py", "old":"diffs = []", "new":"diffs = list()"}
  ]}]
}
```

每次测量输出唯一一行 `RSI_RESULT {"valid":true,"workload":"fs-17-12017","metrics":{"mismatches":0,"peak_bytes":300}}`。约束属于该实验，成本单位、正确性、负载标识、跳过项和复现实验的种子由测量者定义。外部回归命令必须在缺项时返回非零。内置 `verify` 以快档失败项数为主指标，保留各组通过和跳过数。副本缺少本地依赖时，跳过项不可作为全量通过的证据。

运行 `py -3.12 tools/rsi.py 目标 --spec tmp/spec.json`。`variants` 各自基于同一初始版本。可替换为 `--agent`，值为本地提案程序的 JSON 参数数组，使用绝对路径。程序在单独的临时目录启动，从标准输入读取 UTF-8 JSON，包含当前胜者源码、目标、测量、历史与返回格式。标准输出只写一个同上格式的提案对象或 `null`。禁止在提案中夹带命令。编辑权限、判据与门禁固定在宿主。真实调参、刷机、产品发布需要另外的审批与独立验证。

运行目录 `output/runs/rsi/rsi-…` 内有报告、目标、前后测量、日志、候选、胜者补丁和清单。`--check` 接受运行目录，检查归档完整性。查看 `manifest.json` 的 `status`、`adoption` 和各轮原因来判断结果。没有胜者也可能成功跑完实验。仅显式加 `--apply` 才向本地工作树应用通过验证的胜者。执行失败、输入变更、目标文件变脏或基线提交变化时不自动应用。提交仍由开发者单独完成。
