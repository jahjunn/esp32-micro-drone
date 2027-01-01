<p align="center">
  <strong>中文</strong> / <a href="README_EN.md">English</a>　 <a href="#快速开始">仿真</a> · <a href="#软件架构">架构</a> · <a href="#硬件方案">硬件</a> · <a href="docs/BENCH.md">联调</a>
</p>

# [![ESP32 Micro Drone · 轻量四轴无人机 · v9 PCB 俯视图](docs/images/banner.svg)](#硬件方案)

<p align="center">
  <strong>一块 PCB，既是机架，也是飞控底板。</strong>地面站支持手机触控和手柄操作，可离线仿真。<br>
  学生团队的非商业复现项目，参考 <a href="#参考项目与致谢">CF-Drone</a> 的部分飞控设计，使用 AI 辅助分析和编程。
</p>

<p align="center">
  <a href="#验证进度"><img alt="18 组闭环仿真通过，实板联调和首飞待验证" src="docs/images/project-status.svg" height="24"></a>
  <a href="https://github.com/jahjunn/esp32-micro-drone/actions/workflows/software.yml?query=branch%3Amain"><img alt="主分支软件测试与固件构建" src="https://github.com/jahjunn/esp32-micro-drone/actions/workflows/software.yml/badge.svg?branch=main" height="24"></a>
</p>

## 地面站预览

![地面站离线仿真，双摇杆之间显示人工地平仪、横滚、俯仰与航向](docs/images/controller-cockpit.jpg)

**离线仿真** · 左杆控制油门和偏航，右杆控制俯仰和横滚。支持横竖屏触控和实体手柄。图中数值来自模拟器。[地面站使用说明](controller/README.md)

<details>
<summary><strong>查看连接自检、通信诊断与故障演练</strong></summary>

点击右上角齿轮，[连接自检](controller/README.md#连接自检)会显示访问环境、蓝牙接口、当前遥测和解锁受阻的原因。[通信诊断](controller/README.md#通信诊断)可查看收发频率、写入失败次数、遥测序号缺口和最近收发时间。

![地面站设置面板，含连接自检、通信诊断和仿真选项](docs/images/controller-dialog.jpg)

</details>

## 快速开始

### 体验地面站

在仓库根目录用 Node.js 24 运行以下命令。离线体验无需开发板，也无需安装 npm 依赖。

```sh
node controller/dev_server.mjs
```

在电脑上打开 [http://localhost:5173](http://localhost:5173)。页面默认进入离线仿真。点击右上角齿轮，可以模拟低压和大倾角，也可以在[通信演练](controller/README.md#离线通信演练)中分别中断控制帧、暂停遥测或丢弃 3 帧遥测。

**试一次丢帧和超时**

保持上锁，点击齿轮，在「通信演练」里依次做两个操作。

1. 点「丢 3 帧遥测」。在新打开的页面上，序号缺口从 0 变成 **3 帧**，后续遥测继续更新。
2. 点「中断遥测」。接收频率降到 **0 Hz**，出现「遥测超时」。模拟器在中断 1.5 秒后恢复发送。

<p align="center">
  <img width="390" src="docs/images/demo-gap.png" alt="离线演练第一步，序号缺口累计 3 帧，遥测仍在更新">
  <img width="390" src="docs/images/demo-timeout.png" alt="离线演练第二步，遥测超时，频率降至 0 Hz，控制帧仍在发送">
</p>

图中 50 Hz 来自离线仿真。实机遥测目标为 20 Hz，序号缺口也可能包含校验失败的帧，不能直接换算成无线丢包率。

手机通过局域网 HTTP 可体验界面和仿真。实机 BLE 的连接方法见[地面站说明](controller/README.md)。当前 BLE 控制特征未配置操作者身份认证，仅限受控环境联调。

### 运行软件测试

从仓库根目录运行。飞控桌面回归使用 Node.js 24、GCC 和 G++，无需开发板。

```sh
node firmware/test/verify.mjs
npm --prefix controller ci
npm --prefix controller test
npm --prefix controller run build
```

首条命令自动执行 C 单测、18 组合成闭环场景、两种安装方向的驱动模拟与地面站双向协议回放。附加 `--debug` 可关闭编译优化复核。

### 编译固件

使用 PlatformIO Core 6.2.0，从仓库根目录编译两种开发板的固件。

```sh
pio run -d firmware -e esp32-s3-devkitc-1 -e esp32-s3-devkitc-1-n8
```

省略 `-e` 时默认构建 N16R8。实物为 N8 时请按[对接表](docs/BENCH.md)选择带 `-n8` 的环境。

## 验证进度

| 软件验证已完成 | 实机验证待完成 |
| --- | --- |
| 飞控桌面单测、合成闭环仿真、BLE 协议回放、两种 ESP32-S3 配置的固件编译 | 手机实机 BLE、无桨台架联调、实机调参和首次飞行 |

<details>
<summary><strong>查看 P0–P9 各阶段进度</strong></summary>

## 当前进度

| 阶段 | 状态 |
|------|------|
| P0 选型/BOM | ✅ 完成 |
| P1 硬件 | 🟡 v9 原理图、PCB 工程和配套 BOM 已归档，待确认开发板封装和实物装配 |
| P2 软件环境 | ✅ `platformio.ini`（N8 和 N16R8，`espressif32@6.9.0`）、`config.h` 与全仓工程骨架就绪 |
| P3 驱动与通信 | ✅ `mpu6050`、`qmc5883p`、`motor_out`、`vbat`、`status_led`（WS2812 五态/校准灯语）、`ble_server`、`protocol.h` 均已通过 PlatformIO 固件编译 |
| P4 算法+单测 | ✅ 串级 PID 总控、C 桌面测试与固件构建通过，闭环仿真范围见 `docs/ERRATA.md` |
| P5 双核编排 | ✅ `main.cpp`（Core1 400Hz `esp_timer` 周期通知 + Core0 20Hz BLE/遥测/状态灯）已生成 `firmware.bin` 固件镜像，待上板烧录 |
| P6 调试与地面站 | 🟡 地面站已通过 Node 测试及模拟 BLE 浏览器回归，实机联调与调参待完成 |
| P7–P8 首飞与扩展 | ⬜ 尚无实飞记录，航向融合等扩展未实现 |
| P9 归档与发布 | 🟡 双语文档与 CI 已上线，制造资料、实测记录和许可核对待完成 |

详见[工作计划](docs/WORKPLAN.md)与[纠错记录](docs/ERRATA.md)。

</details>

## 能力边界

本期目标是实现姿态自稳、手动飞行和允许漂移的短时悬停。

| 能力 | 是否支持 |
|------|----------|
| 姿态自稳 | 算法与桌面测试已有，待台架及实飞验证 |
| 航向锁定（磁力计） | 驱动已有，航向融合待接入。当前仅控制偏航角速度 |
| BLE 手动飞行 | 通信链路已有，发送目标为 50 Hz，距离与延迟待实测 |
| 短时小范围悬停（会缓慢漂移） | 本期目标，待实机验证 |
| 定高 / 定点 / 定距移动 | 暂不支持，计划在 P8 扩展 |
| 抗风 / 自动航线 | 暂不支持 |

## 软件架构

实机模式下，地面站通过 BLE 发送控制帧，飞控回传遥测。离线时由本地模拟器处理控制帧。图中频率为设计值，实际收发频率和控制周期待实板测量。

![地面站以 50 Hz 为目标发送 13 字节控制帧，飞控以 20 Hz 回传 19 字节遥测。400 Hz 控制环通过四路 20 kHz、10 位 PWM 驱动 8520 电机](docs/images/control-path.svg)

<details>
<summary><strong>展开完整架构图 · BLE、双核任务与电机输出</strong></summary>

```mermaid
flowchart TB
    GS["地面站<br/>触屏摇杆 / 实体手柄"]
    subgraph FC["ESP32-S3 双核飞控"]
        BLE["BLE GATT 服务"]
        IMU["MPU6050 采样与坐标转换"] --> AHRS["低通滤波与 Mahony 解算"]
        AHRS --> CTRL["Core 1 · 400 Hz 控制循环<br/>安全状态机与串级 PID"]
        VBAT["电池电压采样"] --> CTRL
        BLE -->|最新指令及接收时间差| CTRL
        CTRL -->|飞行闭环| MIX["Quad-X 混控与怠速映射"]
        MIX --> PWM["LEDC 四路 PWM"]
        CTRL -->|地面怠速或停机| PWM
        CTRL -.->|遥测快照| MON["Core 0<br/>遥测与控制循环监测"]
        MON -.->|打包遥测| BLE
        MON -->|控制循环停摆时停机| PWM
    end
    GS -->|13 B 控制帧| BLE
    BLE -.->|19 B 遥测帧| GS
    PWM --> MOS["四路 MOS 驱动"] --> MOT["四颗 8520 电机"]
    style FC fill:transparent,stroke:#6a93a7,stroke-width:1.5px
    classDef radio fill:#10374b,stroke:#599fb6,color:#edfaff
    classDef control fill:#085652,stroke:#52c4b7,color:#f2fffc
    classDef power fill:#ffdc9f,stroke:#ba8533,color:#38250c
    class GS,BLE,MON radio
    class IMU,AHRS,VBAT,CTRL,MIX control
    class PWM,MOS,MOT power
```

图中虚线表示遥测回传。电机遥测值来自飞控输出指令，实际转速还需测量。实现细节见[地面站通信](controller/src/ble_adapter.ts)、[双核任务](firmware/src/main.cpp)和[飞控算法](firmware/src/flight/controller.h)。

</details>

<details>
<summary><strong>查看控制频率、帧格式与滤波参数</strong></summary>

- **ESP32-S3 + Arduino/ESP-IDF + FreeRTOS（双核）**
  - Core 1 以 400 Hz 运行控制环，从 IMU 采样、低通滤波、Mahony 解算、串级 PID 到 Quad-X 混控和 PWM 输出。
  - Core 0 以 20 Hz 为目标回传遥测，同时监测控制任务、更新状态灯。地面站按 50 Hz 目标发送控制帧，固件通过 `portMUX` 保护跨核数据。
- **通信协议**采用小端序和 CRC-8 校验。13 字节控制帧以 `0xAA 0x55` 开头，19 字节遥测帧以 `0x55 0xAA` 开头。
- **姿态解算与控制**使用二阶巴特沃斯低通滤波器（陀螺仪 80 Hz，加速度计 40 Hz）、Mahony 四元数、串级 PID 和保均值抗饱和 Quad-X 混控。
- **电机输出**使用四路 LEDC PWM，频率 20 kHz，分辨率 10 位。

</details>

**失联超过 500 ms 时，飞控触发停机保护。** 固件还按倾角分级保护。滤波电压低于 3.5 V 时告警，低于 3.3 V 时锁存回平和限油门。没有高度反馈，无法保证下降速度。地面站急停依赖 BLE，固件未读取预留的 GPIO10。

## 硬件方案

[嘉立创工程](hardware/current/ProPrj_飞控_2026-12-13.epro2) · [板载 BOM（XLSX）](hardware/current/BOM_Board1_Schematic1_2026-12-13.xlsx) · [硬件索引与历史版本](hardware/README.md)

[![v9 主板器件位置，顶层标出 U32、P1 和 P2，底层投影标出 U1、J1 和 C1](docs/images/pcb-map.svg)](docs/EDA_PCB_GUIDE.md)

**机头朝上，俯视主板中央。** 青色标注主控和传感器排母，P2 为磁力计预留。金色标注底层器件在同一视角下的投影。位置和朝向见 [PCB 装配图表](docs/EDA_PCB_GUIDE.md)。

**电机位置** · 俯视机身，机头朝上。横幅箭头标示顺时针（CW）和逆时针（CCW）两种设计转向，实物接线与转向仍需拆桨核对。

| 位置 | 左侧 | 右侧 |
| --- | --- | --- |
| 前排 | M4 · GPIO4 · 顺时针 | M1 · GPIO1 · 逆时针 |
| 后排 | M3 · GPIO6 · 逆时针 | M2 · GPIO2 · 顺时针 |

按[12 月 13 日定稿说明](docs/HARDWARE_PIN_AND_FIRMWARE_CHANGES.md)，GY-521 默认 +X 朝右、+Y 朝前。旧版 +X 朝前的安装需配置 0°。
使用旧接线或不同开发板前，请查看[软硬件对接表与验收记录](docs/BENCH.md)。

| 部件 | 选型 |
|------|------|
| 主控 | ESP32-S3 DevKitC-1（定稿 U32 选型 N8，另提供 N16R8 构建环境） |
| 姿态传感器 | MPU6050 GY-521（I²C） |
| 磁力计 | P2 预留，驱动针对 QMC5883P（I²C 0x2C） |
| 电机 | 8520 空心杯 ×4（1S） |
| 驱动 | AO3400A（N-MOS）×4 + SS34 续流 ×4 |
| 电池 | 1S 3.7V 600mAh ≥25C |
| 电源 | MT3608 升压至 +5V，供 U32 和 P1。P2 接 3V3，VBAT 分压进 ADC |
| 机架 | v9 异形 PCB（118.8 mm 对角轴距，φ8.7 mm 电机孔） |
| 控制 | ESP32-S3 BLE GATT（请求 7.5–15ms 连接间隔）+ 跨平台手柄/地面站（Web Bluetooth / Gamepad / Capacitor App） |

[板载物料速查](docs/LCSC_BOM.md)包含 5 颗 SS34，其中 1 颗用于升压、4 颗用于电机续流。[早期预算](docs/BOM.md)约 ¥78，采用 N16R8。当前 N8 方案总价待核算。

## 安全红线

- 非飞行测试**一律拆桨**。
- 首次飞行必须**系绳或单轴测试架**。
- 上电默认锁定，解锁后先低油门。
- 每次飞行前实测失控保护（failsafe）。
- 人与桨盘面保持距离。

## 目录结构

| 想了解什么 | 从这里开始 |
| --- | --- |
| 一次摇杆输入怎样传到电机 | [摇杆映射](controller/src/flight_logic.ts) → [控制帧](firmware/src/comm/protocol.h) → [飞控主循环](firmware/src/main.cpp) → [混控](firmware/src/flight/mixer.h) |
| PCB、BOM 和固件引脚是否一致 | [原理图网络](docs/EDA_SCHEMATIC_GUIDE.md) · [自动检查](hardware/README.md#软硬件接口自动检查) |
| 如何把串口异常交给队友复现 | [示例日志](firmware/test/fixtures/bench-startup.txt) · [日志分析](docs/BENCH.md#串口日志联调) · [联调记录模板](docs/BENCH_RECORD.md) |

<details>
<summary><strong>展开源码与文档目录</strong></summary>

```
轻量无人机/
├── docs/                  # 文档与台账
│   ├── ARCHITECTURE.md    # 架构与算法
│   ├── WORKPLAN.md        # 工作计划（工作项/验收/依赖）
│   ├── BOM.md             # 物料清单
│   ├── ERRATA.md          # 代码审查纠错与验收台账
│   ├── WOKWI_SIMULATION.md # Wokwi 飞控仿真说明（在线工程 + 原理解析）
│   └── reviews/           # 按日期归档的完整评审报告
├── hardware/              # 硬件索引、v9 板框 DXF 与生成脚本
│   ├── current/           # 当前嘉立创工程与配套 XLSX
│   └── archive/           # 旧版工程与历史物料表
├── firmware/              # 机载固件（ESP32-S3 双核飞控、外设驱动、BLE 通信与 C 桌面测试）
│   ├── platformio.ini     # N16R8、N8 编译与分区配置（锁定 espressif32@6.9.0）
│   ├── src/
│   │   ├── config.h       # 全板引脚、20kHz LEDC PWM、400kHz I²C 与采样周期配置
│   │   ├── main.cpp       # FreeRTOS 双核主入口（Core1 400Hz esp_timer 控制 + Core0 20Hz BLE/LED）
│   │   ├── drivers/       # 硬件驱动（mpu6050 / qmc5883p / motor_out / vbat / status_led）
│   │   ├── flight/        # 飞控算法（types / biquad_lpf / mahony / pid / mixer / safety / controller）
│   │   └── comm/          # BLE GATT 服务端与二进制协议（protocol.h / ble_server.*）
│   └── test/              # C 桌面单测和闭环场景测试
└── controller/            # 移动端触屏地面站（Mode 2 双杆 / 独立油门 + Gamepad + Web Bluetooth + 离线仿真）
```

</details>

## 在线仿真（Wokwi）

Wokwi 的旧版独立示例使用互补滤波和 LED 演示混控。当前仓库的 Mahony、串级 PID、BLE 和停机保护可通过[软件测试](#运行软件测试)检查。

[打开 Wokwi 在线示例](https://wokwi.com/projects/483199611888096257) · [仿真原理与操作说明](docs/WOKWI_SIMULATION.md)

> 示例中 M3 LED 使用 GPIO3。当前 PCB 和固件使用 GPIO6。示例无法验证当前板卡的供电、驱动或飞行表现。

## 参考项目与致谢

感谢 [CF-Drone](https://github.com/songge8/CF-Drone) 的作者和贡献者公开飞控源码，让我们能够学习四路电机输出达到上限或下限时的处理方法。

开发[固件混控抗饱和函数](firmware/src/flight/mixer.h#L41)时，我们将 CF-Drone 的相关源码提供给 AI 辅助分析和改写，并结合本项目的混控需求进行适配。[地面站离线模拟器](controller/src/flight_logic.ts#L303)按本项目固件的混控逻辑实现，便于在电脑上对照验证。

上游项目的许可条款见 [CF-Drone LICENSE](https://github.com/songge8/CF-Drone/blob/83ebe613ae0f893162de7545257fb6330693d8c0/LICENSE)。

[返回顶部](#top) · [English](README_EN.md)
