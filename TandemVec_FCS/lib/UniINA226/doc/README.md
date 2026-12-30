# INA226 / FlyingRC I2C 外置电流计手册

本目录保存项目在用电流计（共轴 I2C2 `PB11(SDA)/PB10(SCL)`，默认地址 `0x40`，分流电阻 300 µΩ）的官方与原厂资料，避免重复联网下载。

## 文件与来源

| 文件 | 版本/规格 | 大小（字节） | SHA-256 | 说明 |
|---|---|---|---|---|
| `ina226-datasheet.pdf` | TI SBOS547C（2011-06 初版，2026-08 修订），41 页 | 1516957 | `d47ac326aebaaa45c5502c2a1000c8441e37808e8d3a0c961f8349827e705dcb` | TI INA226 官方数据手册原件 |
| `ina226-datasheet.md` | MinerU 本地转换 Markdown | 108139 | `c443b87c31884a2adf286dccd569f5ec8ce9c8ac1b2ccdef835f8d9599735c58` | 上述 PDF 的全文转换文本 |
| `FlyingRC-I2C外置电流计产品手册.docx` | FlyingRC® I2C 外置电流计产品手册 | 21468132 | `2d10e98f5f821fc75faf477c390851c9684409ab7565756a131de3c15560bbdb` | 原厂模块接线、尺寸、寄存器配置说明 |

## MinerU 转换来源与档位 manifest

- 工具版本：MinerU `4.5.2`（本地文档中心 + 本地托管 parse-server，GPU 推理，未使用 `--remote` 云端上传）
- 解析档位：`standard`（电子版数据手册）
- 页码范围：`1-41`（命令显式传入 `--pages all`，转换返回 `coordinate_page_count=41`、`page_range="1-41"`、`status="done"`）
- 原文档指纹（MinerU 计算）：`sha256=d47ac326aebaaa45c5502c2a1000c8441e37808e8d3a0c961f8349827e705dcb`，`short_id=d47ac32`
- 正文结构检查：41 个 `<!-- page N of 41 -->` 页码标记齐全（第 1 页至第 41 页），文本约 10.8 万字节，包含寄存器表格与公式。
- 图片说明：Markdown 中的电路图/封装图以 `doc:d47ac32/tier:standard/page:.../block:...` 定位符标注；离线阅读或核对图表时直接对照同目录 `ina226-datasheet.pdf` 对应页（或在本机 MinerU 文档库用 `mineru read "<locator>" --format image -o out.png` 导出）。

## 工程实现与台架核对索引

- 驱动与封装：[`TandemVec_FCS/include/FlyingRcIna226.h`](../../../include/FlyingRcIna226.h)（四档模式：Control / Fast / Smooth / Normal）、本库 [`UniINA226`](../../src/UniINA226.h)、任务与 0x0D/CRSF/MAVLink 遥测下发在 `TandemVec_FCS/src/main.cpp`、`communication.cpp`、`elrs_telemetry.cpp`、`rc_mav_telem.cpp`。
- 总线分配（共轴）：磁力计 IST8310（0x0E）接 **IIC1（PB7/PB6）**；INA226（0x40）接 **IIC2（PB11/PB10）** 与 DPS310 气压计（0x77）共用 400 kHz。详见 [`TandemVec_FCS/docs/电路拓扑参考.md`](../../../docs/电路拓扑参考.md)。
- 2026-12-29 断动力上锁台架实测：IIC1 扫描到 `0x40`，`mfg=0x5449`、`die=0x2260`、`cfg=0x42DF`、`errors=0`，供电电池母线电压 `12.354 V`（无负载时电流 `0.000 A` 属正常），UART6 AnoCom `0x0D` 帧下发 `bat_voltage_v=12.35`。验收细节见 `docs/memory/2026-12-29-天枢智能助手与参数链路真板验收.md` 与 `TandemVec_FCS/docs/电路拓扑参考.md`。
