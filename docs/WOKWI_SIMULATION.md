# Wokwi 飞控仿真说明

> **在线仿真工程**：<https://wokwi.com/projects/483199611888096257>
>
> 基于 `jahjunn/esp32-micro-drone` 固件与 `ProPrj_飞控_2026-12-12.epro2` 原理图整理。
> 仿真已跑通：ESP32-S3 固件真实运行，MPU6050 数据可读，串口持续输出遥测。

本工程仿真的是飞控的**软件逻辑**——把无人机的"大脑"跑起来，验证它能否正确读取 MPU6050、算出姿态角、输出四路电机控制量。它**不是**电路级仿真（电源、MOS 开关、续流二极管那部分属于嘉立创 NGspice / LTspice 的范畴，见 `docs/嘉立创飞控仿真方案.md`）。

---

## 一、5 分钟快速开始

1. 打开上面的 Wokwi 链接（或进入 <https://wokwi.com> 选 **New Project → ESP32-S3 DevKit**）。
2. 若从零搭建：用记事本打开 `wokwi_flight_controller/diagram.json`，全选复制，替换网页里的 `diagram.json`。
3. 同样把 `sketch.ino` 内容替换进网页代码编辑器。
4. 点右上角绿色 **Play**。免费版会先显示 `Compiling project…` 并排队约 10–20 秒，属正常。
5. 点击底部 **Serial Monitor**（串口监视器），波特率 `115200`，即可看到持续输出的遥测数据。

> [!WARNING]
> **务必先关闭浏览器自动翻译**。Edge 等浏览器如果把 wokwi.com 自动翻译成中文，**代码里的英文标识符也会被翻译**：`Wire.read()` 变成 `电线.阅读()`，编译直接报 `expected primary-expression`。
> 解决：点地址栏翻译图标 → "显示原文"，最好选"从不翻译此站点"。本工程的 `sketch.ino` 已改为全英文注释，就是为了避免触发这个问题。

---

## 二、电路里放了什么

共 **11 个元件**，全部是 Wokwi 官方模型，无需额外依赖：

| 元件 | 工程 id | 角色 | 对应真实硬件 |
| --- | --- | --- | --- |
| ESP32-S3 DevKitC (16MB Flash / 8MB PSRAM) | `esp` | 主控，运行固件 | 同款开发板 |
| MPU6050 | `imu` | 六轴姿态传感器，I²C 地址 `0x68` | 同款（GY-521） |
| 电位器 0–4095 | `vbat` | 输出模拟电压，模拟电池检测 | 100k/100k 分压 + ADC |
| LED 红 / 黄 / 绿 / 蓝 ×4 | `m1`–`m4` | 亮度 = PWM 占空比 | **代替** 8520 空心杯电机 |
| 电阻 100Ω ×4 | `rg1`–`rg4` | LED 限流 | 对应栅极电阻 100Ω |
| 串口监视器 | `$serialMonitor` | 显示遥测 | 调试串口 TX/RX |

### 接线（严格对齐项目 `config.h`）

| 信号 | 连接 | 说明 |
| --- | --- | --- |
| I²C | `esp:8 → imu:SDA`，`esp:9 → imu:SCL`，共 3V3/GND | 400kHz Fast Mode |
| 电机 1 | `GPIO1 → 100Ω → LED红 → GND` | PWM 通道 1 |
| 电机 2 | `GPIO2 → 100Ω → LED黄 → GND` | PWM 通道 2 |
| 电机 3 | `GPIO3 → 100Ω → LED绿 → GND` | PWM 通道 3 |
| 电机 4 | `GPIO4 → 100Ω → LED蓝 → GND` | PWM 通道 4 |
| 电池电压 | `vbat:SIG → GPIO5`，电位器另一端接 3V3/GND | 12-bit ADC |
| 遥测 | `TX → Serial Monitor RX`，`RX → TX` | 115200 baud |

> [!CAUTION]
> **关于 M3 引脚，项目自身存在矛盾**：`docs/BOM.md` 和 `firmware/src/config.h` 把 M3 写成 **GPIO3**，但 `docs/EDA_SCHEMATIC_GUIDE.md` 明确要求 **GPIO6**（GPIO3 是 strapping 启动配置脚，上电时被拉高会进下载模式），`docs/ERRATA.md` 也把 GPIO3 列为风险项。
> 本仿真按 `config.h` 用 GPIO3（因为仿的是固件行为）；**你自己的嘉立创原理图以实际连接为准**，若走 GPIO6 需同步改 `PIN_MOTOR_M3`。

---

## 三、固件工作流程（逐段解析）

**① I²C 读取 MPU6050 14 字节 → ② 互补滤波算 Pitch/Roll → ③ 混控四路油门 → ④ PWM 输出 + 串口遥测**

### 1. 初始化

```cpp
Serial.begin(115200);
Wire.begin(8, 9);          // SDA=GPIO8, SCL=GPIO9
Wire.setClock(400000);     // 400kHz，对齐 config.h
// 写 MPU6050 PWR_MGMT_1 = 0x00，清除睡眠位唤醒
pinMode(1, OUTPUT); pinMode(2, OUTPUT);
pinMode(3, OUTPUT); pinMode(4, OUTPUT);
```

### 2. 读传感器（不依赖第三方库）

从寄存器 `0x3B (ACCEL_XOUT_H)` 起连续读 14 字节：三轴加速度(6) + 温度(2) + 三轴角速度(6)。底层 `Wire` 操作，保证在 Wokwi 上一次跑通，不用装 Adafruit 库。

### 3. 互补滤波算姿态

```cpp
axg = ax / 16384.0;   // ±2g 量程 → 16384 LSB/g
gyp = gy / 131.0;     // ±250dps 量程 → 131 LSB/dps
accPitch = atan2(ayg, azg) * 180 / PI;
accRoll  = atan2(-axg, sqrt(ayg*ayg + azg*azg)) * 180 / PI;
pitch = 0.98 * (pitch + gyp * 0.01) + 0.02 * accPitch;
roll  = 0.98 * (roll  + gxp * 0.01) + 0.02 * accRoll;
```

加速度算出的角度长期稳定但有噪声，角速度积分响应快但会累积漂移。按 **98:2** 加权融合——这是最经典的姿态解算入门算法。

### 4. 混控与输出

```cpp
base = 90;  // 基准油门
m1 = base + roll*2 - pitch*2;
m2 = base - roll*2 - pitch*2;
m3 = base + roll*2 + pitch*2;
m4 = base - roll*2 + pitch*2;
analogWrite(GPIO1, m1); ...   // PWM 占空比 → LED 亮度
```

四轴 "X" 型混控的简化版：往前倾时前后电机差动，往左倾时左右电机差动。静止时四路都是 90。

### 5. 电池电压换算

```cpp
vbat = (analogRead(5) / 4095.0) * 3.3 * 2.0;
```

12-bit ADC（0–4095）对应 0–3.3V，乘以分压比 2.0 还原电池电压。

---

## 四、怎么看懂串口输出

每 200ms 打印一行：

```
VBAT=3.96V  P=12.3  R=-5.6  M[112,68,101,79]
```

| 字段 | 含义 | 正常范围 / 说明 |
| --- | --- | --- |
| `VBAT=x.xxV` | 电池电压 | 拖电位器时从 0 到 6.6V 变化（1S 锂电约 3.7–4.2V） |
| `P=` | Pitch 俯仰角（度） | MPU6050 静止时接近 0 |
| `R=` | Roll 横滚角（度） | 同上 |
| `M[a,b,c,d]` | 四路电机 PWM（0–255） | 基准 90，随姿态差动增减，不会超范围（constrain 限制） |

---

## 五、动手验证的两种方法

**方法 1：改电池电压** — 在画布上拖动电位器的旋钮 → 串口 `VBAT=` 数值跟着变。这验证 ADC 采样与分压换算链路。

**方法 2：改姿态** — 点击画布上的 MPU6050 模块 → 属性面板里改 `Acceleration X/Y/Z` → 串口 `P/R` 角度变化，`M[…]` 四路油门跟着混控调整，对应 LED 亮度同步改变。这验证"传感器 → 算法 → 执行器"整条链路。

> [!NOTE]
> 首次启动时 `VBAT` 显示约 0.39V、`P/R=0.0`、`M[90,90,90,90]` 是正常初始状态——电位器处在中位、传感器静止。

---

## 六、能力边界（哪些仿不了）

| 功能 | 状态 | 原因 / 替代方案 |
| --- | --- | --- |
| ESP32 固件执行 | ✅ 支持 | 真实运行 Arduino 代码 |
| MPU6050 I²C 与姿态解算 | ✅ 支持 | 官方模型，串口可见数据 |
| PWM 输出与混控 | ✅ 支持 | 用 LED 亮度表示占空比 |
| ADC 电池检测 | ✅ 支持 | 电位器模拟 |
| BLE 蓝牙控制 | ❌ 不支持 | Wokwi 不模拟 ESP32 蓝牙，需真板验证 |
| QMC5883P 磁力计 | ❌ 不支持 | 官方库无此模型，可用社区自定义芯片替代 |
| 真实电机转动 / 飞行物理 | ❌ 不支持 | 无电机与气流模型，LED 仅表示油门 |
| 电源树 / MOS 开关 / 续流二极管 | ❌ 不支持 | 模拟电路请用嘉立创 NGspice 或 LTspice |

---

## 七、文件清单与工程结构

```
wokwi_flight_controller/
├── diagram.json    电路图：11 元件 + 21 条连线（已校验端点全部有效）
├── sketch.ino      固件：底层 Wire 读寄存器 + 互补滤波 + 混控 + 遥测（全英文注释）
├── wokwi.toml      VS Code Wokwi 插件配置（网页版用不到）
└── README.md       英文速查说明
```

网页版只需要 `diagram.json` 和 `sketch.ino` 两个文件；`wokwi.toml` 只在本地 VS Code 装了 Wokwi 插件时才需要。

---

## 八、常见问题

| 现象 | 原因 | 解决 |
| --- | --- | --- |
| 编译报 `expected primary-expression`，代码里出现中文 | 浏览器自动翻译污染代码 | 关闭站点翻译 → "显示原文" → 重新粘贴干净代码 |
| 一直显示 `Compiling project…` | 免费版编译排队 | 等 10–20 秒即可，不要反复点 Play |
| 串口没输出 | 串口监视器未打开或波特率不对 | 打开 Serial Monitor，设 115200 |
| `P/R` 一直是 0 | MPU6050 静止（加速度 Z=1g 初始化） | 点击 MPU6050 改加速度参数 |
| LED 不亮 | 油门占空比太低或接线被改动 | 检查 GPIO1–4 到 100Ω 电阻到 LED 的连线 |

---

## 九、可以怎么扩展

- **换更真实的算法**：把简化互补滤波换成项目原本的 Mahony / Madgwick 四元数解算。
- **加 PID 控制**：用设定角与实测角的误差做 PID，输出更接近真实飞控。
- **改引脚**：若你的原理图 M3 走 GPIO6，改 `PIN_MOTOR_M3` 并同步 `diagram.json` 连线。
- **加传感器**：Wokwi 有 BMP280、SSD1306 OLED 等模型，可以照项目选配清单扩展。

---

*整理：小舵 for 杜睿 · 2026-12-12 · 基于 jahjunn/esp32-micro-drone 项目与 ProPrj_飞控_2026-12-12.epro2 原理图*
