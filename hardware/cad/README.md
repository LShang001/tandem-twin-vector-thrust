# 共轴双桨 VTVL 飞行器 CAD 设计归档

本目录保存电动共轴双桨 VTVL 飞行器的 SolidCraft（`.sc`）与 STEP 结构模型、光流计底座平滑与全修复检查记录。

## 1. 直接入库的模型（Git 内）

| 文件 | 说明 | 大小 | SHA-256（前 16 位） |
|---|---|---:|---|
| `电动共轴双桨VTVL飞行器.sc` | 2026-12-21 原工程模型 | 35.26 MiB | `1eacf7689bd8ebb4` |
| `电动共轴双桨VTVL飞行器_修复候选_20261224.sc` | 2026-12-24 修复候选版 | 36.17 MiB | `cc2ba3842c860922` |

## 2. 归档在 GitHub Release 的大型模型

以下文件超过 GitHub 单文件 100 MB 推送硬上限或体积较大，已原字节上传到 Release [`cad-models-2026-12-24`](https://github.com/LShang001/tandem-twin-vector-thrust/releases/tag/cad-models-2026-12-24)。下载后将 Release 资产重命名/放回原路径，并按 `SHA256SUMS.json` 核对哈希。

| 原仓库路径 | Release 资产名 | 大小（MiB） | 完整 SHA-256 |
|---|---|---:|---|
| `hardware/cad/光流计底座平滑试验_20261224/光流计底座平滑试验结果.sc` | `coaxial_vtvl_optflow_base_smoothed_20261224.sc` | 118.10 | `df64bd92ffd7a2ddf18b1ea823e22caa0194fc953d22fb9882d871cd90eee6af` |
| `hardware/cad/电动共轴双桨VTVL飞行器.step` | `coaxial_vtvl_20261221.step` | 70.41 | `feb6e7d75244d4f172a2be9aa7edaa80362cd50b65ea8da8219678eabbdad30e` |
| `hardware/cad/电动共轴双桨VTVL飞行器_全修复_20261224.sc` | `coaxial_vtvl_full_repair_20261224.sc` | 53.42 | `b8b5e6ca83014742f215ed1500610826615d5f020c0bfb6920206ab443c18993` |

## 3. 检查图像

- `全修复_外观检查_20261224/`：修复后整机与关键部位六视图、电机座齿轮/光流座/PCB/支腿特写与高亮对照截图（共 16 张）。
- `光流计底座平滑试验_20261224/`：光流计底座局部网格平滑前后特写（65k → 147k 面）及并排对比图（共 3 张）。

## 4. 本地未入库文件说明

按仓库 `.gitignore` 规则，SolidCraft 自动备份文件（`*.sc.bak`）和正在编辑时的锁文件（`*.lock`）不纳入版本控制。`光流计底座平滑试验副本.sc` 与 `电动共轴双桨VTVL飞行器_全修复_20261224.sc` 字节完全相同（SHA-256 同为 `b8b5e6ca...`），故只在 Release 中保留一份具名模型并在清单中注明等价关系。
