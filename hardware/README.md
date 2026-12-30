# 硬件文件索引

## 当前版本 · 2026-12-13

| 文件 | 用途 |
| --- | --- |
| [嘉立创 EDA 工程](current/ProPrj_飞控_2026-12-13.epro2) | 查看定稿原理图、PCB 布局和网络 |
| [板载物料清单（XLSX）](current/BOM_Board1_Schematic1_2026-12-13.xlsx) | 按同版工程核对位号、数量、封装和料号 |
| [v9 板框](board_outline_v9.dxf) · [生成脚本](gen_board_outline_v9.py) | 查看板框几何。开发板排针间距以定稿工程和实物复核为准 |

## 按任务查资料

| 任务 | 入口 |
| --- | --- |
| 核对板载元件和外购件 | [位号与立创料号](../docs/LCSC_BOM.md) · [整机物料与历史预算](../docs/BOM.md) |
| 复核设计和实物 | [原理图网络](../docs/EDA_SCHEMATIC_GUIDE.md) · [PCB 布局和装配](../docs/EDA_PCB_GUIDE.md) |
| 交给软件组 | [U32 焊盘与传感器方向](../docs/HARDWARE_PIN_AND_FIRMWARE_CHANGES.md) · [板型选择与无桨验收](../docs/BENCH.md) · [联调记录模板](../docs/BENCH_RECORD.md) |

当前 U32 的 BOM 型号为 N8。封装名含 `1U-N8`，请对照实物确认排距和天线位置。固件默认仍构建 N16R8，N8 需显式选取带 `-n8` 的环境。

## 软硬件接口自动检查

硬件组重新导出工程和 BOM 后，或软件组修改引脚、分压倍率和编译环境后，从仓库根目录运行。需要 Python 3.10+ 和 PATH 中的 G++。第一次使用先安装依赖。

```sh
python -m pip install openpyxl==3.1.5
python -X utf8 hardware/check_interfaces.py
```

[检查器](check_interfaces.py)只读文件，默认从 `hardware/current/` 读取唯一一份 `.epro2` 和一份 `.xlsx`，跳过 Excel 的 `~$` 锁文件。要在替换前试查新文件，把两份导出放在同一目录，执行 `python -X utf8 hardware/check_interfaces.py --current "候选目录"`。可用 `--firmware` 指定另一份含 `platformio.ini` 和 `src/config.h` 的固件目录。

| 检查内容 | 出现差异时怎么查 |
| --- | --- |
| 原理图、PCB 和 BOM | 按位号展开分组数量，核对器件、封装、值、厂商和供应商料号。先确认 XLSX 来自同一版工程 |
| 原理图与 PCB 的网络 | 将原理图显式标记的网络按导线端点关联到符号脚，再和 PCB 的 `PAD_NET` 比较。若只改了其中一边，会列出两侧不同的引脚 |
| U32 与固件 | 从 PCB 焊盘网络追到 U32 符号脚名，按两个环境的编译宏对比 4 路 PWM、SDA、SCL 和电压采样。例如 `M3_PWM U32.6 GPIO6，固件 PIN_MOTOR_M3=3` 表示固件仍用旧引脚。GPIO10/11 按预留网络核对 |
| v9 网络 | 按[网络表](../docs/EDA_SCHEMATIC_GUIDE.md)检查四路栅极、下拉、漏极与续流路径，P1/P2 接口、升压和供电网络。内部网络按焊盘集合比对，允许自动编号变化 |
| 电压与板型 | 按 BOM 的 `1 + R3 / R4` 计算标称倍率。校准偏差不足 5% 时提示核对表读，达到 5% 时按配置错误处理。核对 U32 对应的 RGB、两套环境的启动标识、Flash、分区及 PSRAM 宏 |

退出码 `0` 表示所查项目一致，仍需查看板型提示。`1` 表示有差异，`2` 表示文件、格式或预处理异常。运行 `python -X utf8 hardware/test_interfaces.py -v` 可在临时副本中复测故障样例。[GitHub Actions](../.github/workflows/software.yml) 也会运行这两项检查。

适用范围为当前单页原理图、单 PCB 的嘉立创专业版导出。原理图检查支持未镜像、直角旋转的符号和直接落在引脚上的命名导线端点。电源符号与未命名内部网络按 PCB 焊盘核对。脚本用 G++ 预处理当前两套环境的 `-D` 宏，未验证实际走线或执行完整 PlatformIO 构建。改版时若主动调整了拓扑或导出格式，请同时复核规则和测试。仍需在 EDA 中执行 ERC/DRC，并完成[无桨验收](../docs/BENCH.md)。

## 历史版本

| 文件 | 对应范围 |
| --- | --- |
| [2026-12-12 嘉立创工程](archive/2026-12-12/ProPrj_飞控_2026-12-12.epro2) | [Wokwi 示例](../docs/WOKWI_SIMULATION.md)使用的旧版原理图 |
| [历史物料参考表（CSV）](archive/drone_bom.csv) | 具体对应的工程版本待确认。旧表列出 R1 为 82 kΩ、SS34 共 6 颗，当前 XLSX 列出 R1 为 75 kΩ、SS34 共 5 颗 |

更新工程时，将上一版工程和配套导出表一起移入 `archive/YYYY-MM-DD/`，再将新版放入 `current/` 并同步更新位号表、引脚表、布局说明及双语首页链接。
