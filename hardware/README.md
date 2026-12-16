# 硬件文件索引

## 当前版本 · 2026-12-13

| 文件 | 用途 |
| --- | --- |
| [嘉立创 EDA 工程](current/ProPrj_飞控_2026-12-13.epro2) | 查看定稿原理图、PCB 布局和网络 |
| [板载物料清单（XLSX）](current/BOM_Board1_Schematic1_2026-12-13.xlsx) | 按同版工程核对位号、数量、封装和料号 |
| [v9 板框](board_outline_v9.dxf) · [生成脚本](gen_board_outline_v9.py) | 查看板框几何。开发板排针间距以定稿工程和实物复核为准 |

整机费用参考[项目预算](../docs/BOM.md)。预算沿用 N16R8 方案，当前工程的 U32 选型为 N8。联调前请核对[引脚与安装方向](../docs/HARDWARE_PIN_AND_FIRMWARE_CHANGES.md)和[台架验收表](../docs/BENCH.md)。

## 历史版本

| 文件 | 对应范围 |
| --- | --- |
| [2026-12-12 嘉立创工程](archive/2026-12-12/ProPrj_飞控_2026-12-12.epro2) | [Wokwi 示例](../docs/WOKWI_SIMULATION.md)使用的旧版原理图 |
| [历史物料参考表（CSV）](archive/drone_bom.csv) | 具体对应的工程版本待确认。旧表列出 R1 为 82 kΩ、SS34 共 6 颗，当前 XLSX 列出 R1 为 75 kΩ、SS34 共 5 颗 |

更新工程时，将上一版工程和配套导出表一起移入 `archive/YYYY-MM-DD/`，再将新版放入 `current/` 并同步更新文档链接。
