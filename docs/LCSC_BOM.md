# 板载物料速查 · 2026-12-13

按[配套 XLSX](../hardware/current/BOM_Board1_Schematic1_2026-12-13.xlsx)的行序列出 17 项、40 个位号。表内数量包含 D7，装配时另记实装与空贴。封装及厂商型号见原表，换版时同时更新本页和[硬件索引](../hardware/README.md)。

| 位号 | 规格 / 型号 | 数量 | 立创料号 |
| --- | --- | ---: | --- |
| C1 | 470uF | 1 | C160618 |
| C2、C5、C8 | 10uF | 3 | C15850 |
| C3、C6、C9、C10 | 100nF | 4 | C49678 |
| D1、D3、D4、D5、D6 | SS34 | 5 | C115205 |
| D7 | SMF3.3A | 1 | C51891832 |
| H1、H2、H3、H4 | LAIL-PZ2.54-2P-L | 4 | C54950603 |
| J1 | B2B-PH-K-S(LF)(SN) | 1 | C131337 |
| L1 | 22uH | 1 | C177244 |
| P1 | 2.54-1*8P母环保 | 1 | C27438 |
| P2 | 2.54-1*5P母 | 1 | C50950 |
| Q1、Q2、Q3、Q4 | AO3400A | 4 | C20917 |
| R1 | 75kΩ | 1 | C17819 |
| R2、R_PD1、R_PD2、R_PD3、R_PD4 | 10kΩ | 5 | C17414 |
| R3、R4 | 100kΩ | 2 | C149504 |
| R_G1、R_G2、R_G3、R_G4 | 100Ω | 4 | C17408 |
| U1 | MT3608 | 1 | C84817 |
| U32 | ESP32-S3-DEVKITC-1-N8 | 1 | C20438410 |

## 容易混淆的项目

- D1 用于升压，D3–D6 用于四路电机续流，共 5 颗 SS34。当前设计没有 D2。
- R1、R2 是升压反馈电阻。R3、R4 才是电池采样分压电阻。
- U32 已列入板载表。P1、P2 是排母，GY-521 和磁力计模块另计。H1–H4 是电机接口。
- D7 的首版空贴建议见[硬件说明](HARDWARE_PIN_AND_FIRMWARE_CHANGES.md)。本表不记录实际焊接状态。

[整机预算与外购件](BOM.md) · [网络核对](EDA_SCHEMATIC_GUIDE.md) · [早期选型存档](https://github.com/jahjunn/esp32-micro-drone/blob/e0e5f5b4d08cc19b681761cd6e2e8fa8c32df756/docs/LCSC_BOM.md)
