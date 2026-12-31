![ESP32 Micro Drone · v9 PCB 机架俯视图](docs/images/banner.svg)

# ESP32 Micro Drone · 轻量四轴无人机

**简体中文** · [English](README_EN.md)

[![ESP32-S3 · PlatformIO · 待台架验证](docs/images/project-status.svg)](#验证进度)
[![主分支软件测试与固件构建](https://github.com/jahjunn/esp32-micro-drone/actions/workflows/software.yml/badge.svg?branch=main)](https://github.com/jahjunn/esp32-micro-drone/actions/workflows/software.yml?query=branch%3Amain)

这是一个由学生团队开展的**非商业复现与学习项目**。我们参考 [CF-Drone](#参考项目与致谢) 的部分飞控设计，结合 AI 辅助分析和编程，学习如何把飞控算法、机载硬件和地面站整合到一架微型四轴无人机上。

异形 PCB 兼作机架，双核 ESP32-S3 运行飞控程序，驱动四颗 8520 空心杯电机。地面站通过 BLE 发送来自手机触屏或实体手柄的控制指令。

[离线体验与构建](#快速开始) · [系统架构图](#软件架构) · [地面站说明](controller/README.md) · [软硬件对接与验收](docs/BENCH.md)

## 验证进度

| 已验证 | 待验证 |
| --- | --- |
| 飞控桌面单测、合成闭环仿真、BLE 协议回放、两种 ESP32-S3 配置的固件编译 | 手机实机 BLE、无桨台架联调、实机调参和首次飞行 |

## 地面站预览

地面站支持横竖屏双摇杆、实体手柄和离线仿真。点击齿轮，[连接自检](controller/README.md#连接自检)会显示访问环境、蓝牙接口、当前遥测和解锁受阻的原因。[通信诊断](controller/README.md#通信诊断)可查看收发频率、写入失败次数、遥测序号缺口和最近收发时间。下图使用离线仿真数据。

| 主操控界面 | 连接自检、通信诊断与仿真 |
| :---: | :---: |
| ![地面站主界面，含人工地平仪、电压显示和双摇杆](docs/images/controller-cockpit.jpg) | ![地面站设置面板，含连接自检、通信诊断和仿真选项](docs/images/controller-dialog.jpg) |

## 快速开始

### 体验地面站

在仓库根目录用 Node.js 24 运行以下命令。离线体验无需开发板，也无需安装 npm 依赖。

```sh
node controller/dev_server.mjs
```

在电脑上打开 [http://localhost:5173](http://localhost:5173)。页面默认进入离线仿真。点击右上角齿轮，可以模拟低压和大倾角，也可以在[通信演练](controller/README.md#离线通信演练)中中断控制帧、暂停遥测、冻结序号或丢弃 3 帧遥测。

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

想在电脑上演练，可运行 `node firmware/test/verify.mjs --live --bench`。它按 400 Hz 节拍回放控制帧，再分别测量上锁、怠速和闭环的计算耗时。全程不连接硬件，[结果解读](docs/BENCH.md#软件侧性能复核)与实板验收分开。

### 编译固件

使用 PlatformIO Core 6.2.0，从仓库根目录编译两种开发板的固件。

```sh
pio run -d firmware -e esp32-s3-devkitc-1 -e esp32-s3-devkitc-1-n8
```

省略 `-e` 时默认构建 N16R8。实物为 N8 时请按[对接表](docs/BENCH.md)选择带 `-n8` 的环境。

## 能力边界

本期目标是实现姿态自稳、手动飞行和允许漂移的短时悬停。

| 能力 | 是否支持 |
|------|----------|
| 姿态自稳 | 算法与桌面测试已有，待台架及实飞验证 |
| 航向锁定（磁力计） | ⏳ 驱动已有，尚未接入姿态融合；当前仅控制偏航角速度 |
| BLE 手动飞行 | 通信链路已有；50Hz 为发送目标，距离与延迟待实测 |
| 短时小范围悬停（会缓慢漂移） | ⏳ 本期目标，待实机验证 |
| 定高 / 定点 / 定距移动 | ❌（P8 扩展） |
| 抗风 / 自动航线 | ❌ |

## 硬件方案

[嘉立创工程](hardware/current/ProPrj_飞控_2026-12-13.epro2) · [板载 BOM（XLSX）](hardware/current/BOM_Board1_Schematic1_2026-12-13.xlsx) · [硬件索引与历史版本](hardware/README.md)

v9 的 M3 使用 GPIO6。按[12 月 13 日定稿说明](docs/HARDWARE_PIN_AND_FIRMWARE_CHANGES.md)，GY-521 默认 +X 朝右、+Y 朝前。旧版 +X 朝前的安装需配置 0°。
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

## 软件架构

实机连接时，地面站通过 BLE 写入控制帧，飞控通过 BLE 通知回传遥测。离线仿真时，地面站把控制帧交给本地模拟器处理。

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
```

图中虚线表示遥测回传。电机遥测值来自飞控输出指令，实际转速还需测量。实现细节见[地面站通信](controller/src/ble_adapter.ts)、[双核任务](firmware/src/main.cpp)和[飞控算法](firmware/src/flight/controller.h)。

- **ESP32-S3 + Arduino/ESP-IDF + FreeRTOS（双核）**
  - Core1：400Hz 实时控制（读 IMU → LPF → Mahony → 串级 PID → Quad-X → PWM）
  - Core0：20 Hz 遥测、控制任务监测与状态灯更新。地面站按 50 Hz 目标发送控制帧，固件通过 `portMUX` 保护跨核数据
- **通信协议**：13B 下行控制帧（`0xAA 0x55`）+ 19B 上行遥测帧（`0x55 0xAA`），小端序紧凑二进制 + CRC-8 校验
- **算法**：二阶巴特沃斯 LPF（陀螺80Hz / 加计40Hz）+ Mahony 四元数 + 串级 PID + 保均值抗饱和 Quad-X 混控
- **输出**：LEDC 4× PWM，20kHz / 10bit
- **安全**：失联超过 500 ms、倾角分级保护、滤波电压低于 3.5 V 时告警，低于 3.3 V 时锁存回平和限油门。无高度反馈，无法保证下降速度。地面站急停依赖 BLE，GPIO10 仅预留网络，固件未读取。

## 目录结构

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

## 在线仿真（Wokwi）

Wokwi 的旧版独立示例使用互补滤波和 LED 演示混控。当前仓库的 Mahony、串级 PID、BLE 和停机保护可通过[软件测试](#运行软件测试)检查。

- **在线工程（可直接打开运行）**：<https://wokwi.com/projects/483199611888096257>
- **仿真原理与操作说明**：[docs/WOKWI_SIMULATION.md](docs/WOKWI_SIMULATION.md)

> 示例中 M3 LED 使用 GPIO3。当前 PCB 和固件使用 GPIO6。示例无法验证当前板卡的供电、驱动或飞行表现。

## 安全红线

- 非飞行测试**一律拆桨**；
- 首次飞行必须**系绳或单轴测试架**；
- 上电默认锁定，解锁后先低油门；
- failsafe 每次飞行前实测；
- 人与桨盘面保持距离。

## 当前进度

| 阶段 | 状态 |
|------|------|
| P0 选型/BOM | ✅ 完成 |
| P1 硬件 | 🟡 v9 原理图、PCB 工程和配套 BOM 已归档，待确认开发板封装和实物装配 |
| P2 软件环境 | ✅ `platformio.ini`（N8 和 N16R8，`espressif32@6.9.0`）、`config.h` 与全仓工程骨架就绪 |
| P3 驱动与通信 | ✅ `mpu6050`、`qmc5883p`、`motor_out`、`vbat`、`status_led`（WS2812 五态/校准灯语）、`ble_server`、`protocol.h` 全部落盘并通过 PlatformIO 固件编译 |
| P4 算法+单测 | ✅ 串级 PID 总控、C 桌面测试与固件构建通过，闭环仿真范围见 `docs/ERRATA.md` |
| P5 双核编排 | ✅ `main.cpp`（Core1 400Hz `esp_timer` 周期通知 + Core0 20Hz BLE/遥测/状态灯）已完成并成功生成 `firmware.bin` 固件镜像；待硬件上板烧录 |
| P6 调试与地面站 | 🟡 地面站已通过 Node 测试及模拟 BLE 浏览器回归；实机联调与调参待完成 |
| P7–P8 首飞与扩展 | ⬜ 尚无实飞记录，航向融合等扩展未实现 |
| P9 归档与发布 | 🟡 双语文档与 CI 已上线，制造资料、实测记录和许可核对待完成 |

详见[工作计划](docs/WORKPLAN.md)与[纠错记录](docs/ERRATA.md)。

## 参考项目与致谢

感谢 [CF-Drone](https://github.com/songge8/CF-Drone) 的作者和贡献者公开飞控源码，让我们能够学习四路电机输出达到上限或下限时的处理方法。

开发[固件混控抗饱和函数](firmware/src/flight/mixer.h#L41)时，我们将 CF-Drone 的相关源码提供给 AI 辅助分析和改写，并结合本项目的混控需求进行适配。[地面站离线模拟器](controller/src/flight_logic.ts#L303)按本项目固件的混控逻辑实现，便于在电脑上对照验证。

上游项目的许可条款见 [CF-Drone LICENSE](https://github.com/songge8/CF-Drone/blob/83ebe613ae0f893162de7545257fb6330693d8c0/LICENSE)。
