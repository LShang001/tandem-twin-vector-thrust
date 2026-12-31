# UniGNC 工具导航

从仓库根运行。需要找工程源码、模型或文档时先看 [项目地图](../docs/PROJECT-MAP.md)。

## 整理本机工作区

| 命令 | 用途 |
|---|---|
| `py -3.12 tools/workspace.py` | 只读列出临时目录顶层待分类项及各类运行数量，不能据此判断可删除 |
| `py -3.12 tools/workspace.py --new baro-check` | 创建 `tmp/work/日期-baro-check/`，遇到同名目录停止 |
| `py -3.12 tools/workspace.py --index` | 刷新本机 `output/index.html`，浏览源码入口、备份、记录、交付包与实验状态 |
| `py -3.12 tools/workspace.py --find nav_hf31/candidate.csv` | 按原文件路径片段查找历史压缩包或现有副本 |
| `py -3.12 tools/run_evidence.py --check <运行目录>` | 逐项核验清单。实验是否通过另看 `status` |

`output/archive/日期/files.csv` 中 `original` 为仓库内原路径，`location` 指向压缩包或相同文件。`archive` 成员按原路径解压，`duplicate` 可从已校验的相同文件取回，`relocated` 的新路径直接指向文件，`cache` 是已回收的构建缓存，没有恢复包。取回旧实验时先解到新的任务目录，不要覆盖工作树。实验脚本可能记录了本机路径、串口和私有配置，不要直接运行或公开上传。

## 工具分工

| 任务 | 入口 |
|---|---|
| 回归与留证 | [总验证](verify-all.py) · [单次实验](run_evidence.py) · [自动改进](rsi_lab/README.md) |
| 文档和参数 | [生成站点](build-docs.py) · [同步参数](sync-params.py) · [构建独立页面](build-standalone.py) |
| 固件与串口 | [烧录后检查](verify_board.py) · [调试控制台](dbg_console.py) · [HIL](hil/README.md) · [机载通信](../TandemVec_FCS/docs/S05-机载制导协议.md) |
| 地面站 | [LinkHub](../TandemVec_FCS/GCS/linkhub/README.md) · [地面站冒烟](gcs_smoke.py) · [平板验收](tablet_check.py) |
| 专用工具 | [固件工具](../TandemVec_FCS/tools/) · [研究脚本](../scripts/) · [视频工具](video-kit/) |

`check-*.py` 和 `check_*.py` 是现有检查入口。`py -3.12 tools/verify-all.py --list` 可查实际纳入的检查项。
