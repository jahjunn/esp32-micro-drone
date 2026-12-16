# 轻量无人机（ESP32 + 有刷 8520）

一个自制的微型四轴飞控学习项目：**板即机架**（嘉立创异形 PCB 当机架），
**ESP32-S3** 主控，**MPU6050 + QMC5883P**，**8520 空心杯**，**BLE 蓝牙低延迟手机/手柄控制**。

> 目标：**能姿态自稳、航向锁定、手动飞行、短时小范围悬停**（允许漂移）。
> 不追求高精度定点/定高，先把"能大致飞"跑通。

**当前阶段为无桨台架联调前的软件验证。** v9 固件的 M3 已从 GPIO3 改为 GPIO6。
使用旧接线或不同开发板前，请先看[软硬件对接表与验收记录](docs/BENCH.md)。尚无实飞数据。

## 能力边界

| 能力 | 是否支持 |
|------|----------|
| 姿态自稳 | 算法与桌面测试已有，待台架及实飞验证 |
| 航向锁定（磁力计） | ⏳ 驱动已有，尚未接入姿态融合；当前仅控制偏航角速度 |
| BLE 手动飞行 | 通信链路已有；50Hz 为发送目标，距离与延迟待实测 |
| 短时小范围悬停（会缓慢漂移） | ⏳ 本期目标，待实机验证 |
| 定高 / 定点 / 定距移动 | ❌（P8 扩展） |
| 抗风 / 自动航线 | ❌ |

## 硬件方案

| 部件 | 选型 |
|------|------|
| 主控 | ESP32-S3-N16R8 开发板（双核 240MHz，16MB/8MB，USB-C） |
| 姿态传感器 | MPU6050 GY-521（I²C） |
| 磁力计 | QMC5883P（I²C 0x2C） |
| 电机 | 8520 空心杯 ×4（1S） |
| 驱动 | AO3400（N-MOS）×4 + SS34 续流 ×4 |
| 电池 | 1S 3.7V 600mAh ≥25C |
| 电源 | 1S → MT3608 升 5V → ESP32；VBAT 分压进 ADC |
| 机架 | v9 异形 PCB（118.8 mm 对角轴距，φ8.7 mm 电机孔） |
| 控制 | ESP32-S3 BLE GATT（请求 7.5–15ms 连接间隔）+ 跨平台手柄/地面站（Web Bluetooth / Gamepad / Capacitor App） |

**成本**：必购 ≈¥78（PCB 用打样券 ≈¥70）。

## 软件架构

- **ESP32-S3 + Arduino/ESP-IDF + FreeRTOS（双核）**
  - Core1：400Hz 实时控制（读 IMU → LPF → Mahony → 串级 PID → Quad-X → PWM）
  - Core0：BLE GATT 50Hz 控制下行 / 10–20Hz 遥测上行（`portMUX` 跨核零积压同步）、安全监控、状态灯
- **通信协议**：13B 下行控制帧（`0xAA 0x55`）+ 19B 上行遥测帧（`0x55 0xAA`），小端序紧凑二进制 + CRC-8 校验
- **算法**：二阶巴特沃斯 LPF（陀螺80Hz / 加计40Hz）+ Mahony 四元数 + 串级 PID + 保均值抗饱和 Quad-X 混控
- **输出**：LEDC 4× PWM，20kHz / 10bit
- **安全**：失联超过 500 ms、倾角分级保护、3.5 V 低压告警、3.3 V 以下锁存回平和限油门。无高度反馈，无法保证下降速度。地面站急停依赖 BLE，GPIO10 开关未接入固件。

## 移动端触屏地面站界面

支持横竖屏的双拇指 Web 地面站（支持 Android Chrome/Edge 浏览器、实体手柄接入与安全状态/混控离线仿真）：

| 主操控界面（人工地平仪 / 实时电压 / 双拇指摇杆） | 设置与仿真测试弹窗（原生 `<dialog>` / 布局与舵量切换） |
|:---:|:---:|
| ![地面站主界面](docs/images/controller-cockpit.jpg) | ![设置与仿真面板](docs/images/controller-dialog.jpg) |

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
├── hardware/              # 板框 DXF 与生成脚本，当前以 v9 为准
├── firmware/              # 机载固件（ESP32-S3 双核飞控、外设驱动、BLE 通信与 C 桌面测试）
│   ├── platformio.ini     # N16R8 编译与分区配置（锁定 espressif32@6.9.0）
│   ├── src/
│   │   ├── config.h       # 全板引脚、20kHz LEDC PWM、400kHz I²C 与采样周期配置
│   │   ├── main.cpp       # FreeRTOS 双核主入口（Core1 400Hz esp_timer 控制 + Core0 20Hz BLE/LED）
│   │   ├── drivers/       # 硬件驱动（mpu6050 / qmc5883p / motor_out / vbat / status_led）
│   │   ├── flight/        # 飞控算法（types / biquad_lpf / mahony / pid / mixer / safety / controller）
│   │   └── comm/          # BLE GATT 服务端与二进制协议（protocol.h / ble_server.*）
│   └── test/              # C 桌面单测和闭环场景测试
└── controller/            # 移动端触屏地面站（Mode 2 双杆 / 独立油门 + Gamepad + Web Bluetooth + 离线仿真）
```

## 快速开始

从仓库根目录运行。桌面回归使用 Node.js 24、GCC 和 G++，无需开发板。固件构建使用 PlatformIO Core 6.2.0。

```sh
node firmware/test/verify.mjs
npm --prefix controller ci
npm --prefix controller test
npm --prefix controller run build
pio run -d firmware
```

首条命令自动执行 C 单测、18 组合成闭环场景、C++ 驱动模拟与地面站双向协议回放。附加 `--debug` 可关闭编译优化复核。最后一条只编译，不烧录。

只体验离线仿真可运行 `node controller/dev_server.mjs`，按终端提示在浏览器中打开。手机局域网 HTTP 仅用于界面和仿真，真实 BLE 连接见[地面站说明](controller/README.md)。
当前 BLE 控制特征未配置操作者身份认证，仅限受控环境联调。

## 在线仿真（Wokwi）

不想等硬件到货也能先验证飞控软件链路：用 Wokwi 在浏览器里跑 ESP32-S3 固件 + MPU6050，观察姿态解算与四路电机混控。

- **在线工程（可直接打开运行）**：<https://wokwi.com/projects/483199611888096257>
- **仿真原理与操作说明**：[docs/WOKWI_SIMULATION.md](docs/WOKWI_SIMULATION.md)

> 该仿真验证的是固件逻辑（I²C 读传感器 → 互补滤波算姿态 → 混控输出 PWM），**不含**电源/MOS 开关等模拟电路；后者请用嘉立创 NGspice / LTspice 仿真。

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
| P1 硬件 | 🟡 v9 板框、原理图和 PCB 指南已有，待确认开发板封装和实物装配 |
| P2 软件环境 | ✅ `platformio.ini`（N16R8 `espressif32@6.9.0`）、`config.h` 与全仓工程骨架就绪 |
| P3 驱动与通信 | ✅ `mpu6050`、`qmc5883p`、`motor_out`、`vbat`、`status_led`（WS2812 五态/校准灯语）、`ble_server`、`protocol.h` 全部落盘并通过 PlatformIO 固件编译 |
| P4 算法+单测 | ✅ 串级 PID 总控、C 桌面测试与固件构建通过，闭环仿真范围见 `docs/ERRATA.md` |
| P5 双核编排 | ✅ `main.cpp`（Core1 400Hz `esp_timer` 硬件触发 + Core0 20Hz BLE/遥测/状态灯）已完成并成功生成 `firmware.bin` 固件镜像；待硬件上板烧录 |
| P6 调试与地面站 | 🟡 地面站与安全状态/混控仿真已通过 Node 单测；实机联调与调参待完成 |
| P7–P9 | ⬜ 未开始 |

详见 `docs/WORKPLAN.md` 与 `docs/ERRATA.md`。
