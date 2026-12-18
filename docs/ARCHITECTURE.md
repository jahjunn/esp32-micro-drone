# 轻量无人机飞控 —— 架构设计文档（ARCHITECTURE）

本文记录学生团队非商业复现项目的当前实现。设计依据见[硬件索引](../hardware/README.md)，台架实测状态见[验收表](BENCH.md)。

## 1. 设计基线

| 项目 | 选型 | 备注 |
|------|------|------|
| 主控 | **ESP32-S3 DevKitC-1**（定稿 U32 选型 N8，保留 N16R8 环境） | 内置 WiFi/BLE；Core0 通信、Core1 控制；封装见[对接表](BENCH.md) |
| 运行时 | **FreeRTOS 双核** | 控制与通信任务分核运行，`portMUX` 保护共享数据 |
| 开发框架 | **Arduino / ESP-IDF（PlatformIO）** | Arduino 上手快，必要时可下沉到 ESP-IDF |
| 主传感器 | **MPU6050**（I²C） | 3 轴加速度 + 3 轴陀螺仪 |
| 磁力计 | **QMC5883P**（I²C 0x2C） | 航向融合待实现；当前驱动尚未接入主循环，与 L 版寄存器不兼容 |
| 执行机构 | **4× 8520 空心杯 + 4× AO3400A + 4× SS34 续流** | 1S 直驱，低边 MOS |
| 电机 PWM | **LEDC 20kHz / 10bit** | 有刷高频 PWM（非舵机 50Hz） |
| 电池 | **1S 3.7V 600mAh ≥25C** | 电流、续航待测 |
| 电源 | **1S → MT3608 升 5V → ESP32**；P1 接 +5V，P2 接 3V3；**VBAT 分压进 ADC** | 1S 直接进 AMS1117 压差不够 |
| 控制链路 | **ESP32-S3 BLE GATT（请求 7.5–15 ms 连接间隔）+ 跨平台手柄/地面站（Web Bluetooth / Gamepad / Capacitor）** | 13B 下行控制帧 + 19B 上行遥测帧（CRC-8），距离与延迟待实测 |
| 机架 | **嘉立创异形 PCB（板即机架）** | v9 对角轴距 118.8 mm |
| 算法 | **二阶巴特沃斯 LPF + Mahony 四元数 + 串级 PID + 保均值抗饱和 Quad-X** | 与成熟开源方案对齐 |
| 控制频率 | **内环 400Hz / 外环 100Hz / BLE 下行 50Hz / 遥测 20 Hz（目标）** | 见 §6 |
| 安全 | 五态状态机：失联 500ms / 倾角分级救机/极端倾角锁死、3.5V/3.3V 分级低压、解锁联锁、电机总闸门、BLE 急停 | 见 §5.6 |
| 构建/IDE | VSCode + PlatformIO（固件）+ Node.js / Vite / Capacitor（地面站） | 固件与地面站双端单测统一管理 |

### 1.1 选型与验证范围

ESP32-S3 集成 BLE，四路有刷电机由板上 MOS 管驱动。固件分别为 N8 和 N16R8 构建。板端时序、实际通信延迟、推力和续航均待测。

### 1.2 参考项目（选型依据）

| 项目 | 参考点 |
|------|--------|
| [CF-Drone](https://github.com/songge8/CF-Drone/tree/83ebe613ae0f893162de7545257fb6330693d8c0) | 学习参考；对照 `control.ino`、`pid.h`、`motors.ino`、`safety.ino`、`imu.ino`、`estimate.ino`、`log.ino`、`parameters.ino`，取舍见下表 |
| Micro ESP32 Drone（45 元方案） | ESP32 双核分工、网页/移动端触屏遥控、Mahony + LPF、倾角保护 |
| Crazyflie | 空心杯 + PCB 机架 + 小轴距 + BLE 紧凑二进制通信的标杆 |
| Quicksilver / EmuFlight | 串级 PID + 保均值抗饱和 Quad-X 混控的通用结构 |

CF-Drone 对照版本为 `83ebe613`。团队在开发混控抗饱和函数时将相关源码交给 AI 辅助分析和改写，再结合本机混控需求适配。详见[参考项目与致谢](../README.md#参考项目与致谢)。

| 参考做法 | 本项目取舍 |
|---|---|
| 角度到角速度再到混控、围绕平均输出等比缩小差动 | 结构可参考，我们已有对应实现；不移用其118mm机型PID参数 |
| FLU 控制与 RL/RR/FR/FL 电机数组顺序 | 保持本项目FRD及M1右前/M2右后/M3左后/M4左前；先核对轴向和物理力矩，再讨论迁移 |
| PID 对误差微分并低通 D 项 | 保留测量值微分与条件抗饱和；D 项额外滤波仅在噪声与相位测量支持时评估 |
| 参数表、Flash 持久化、RAM 环形日志 | 借鉴小范围参数管理和日志思路；后续优先记录现有遥测，机载日志再按调参需要增项；不在400Hz控制路径进行Flash写入或大量打印 |
| 多种遥控协议、Wi-Fi网页控制与扩展传感器 | 当前继续BLE紧凑协议、MPU6050及自稳手动飞行范围；不据参考库的功能数量扩大目标 |
| 低压持续判定、传感器就绪驱动循环 | 作为后续时序/压降评估参考；保留当前3.5/3.3V分级保护、锁存规则及400/100Hz调度，参数修改须有本机证据 |

上游[许可条款](https://github.com/songge8/CF-Drone/blob/83ebe613ae0f893162de7545257fb6330693d8c0/LICENSE)与本项目的发布方式仍需核对。

## 2. 系统架构总览

[首页架构图](../README.md#软件架构)展示实机数据流。各阶段对应以下源码入口。

| 路径 | 处理方式 |
| --- | --- |
| 地面站 → 飞控 | [输入合成](../controller/src/flight_logic.ts)将右杆前推转换为 FRD 负俯仰。[BLE 适配层](../controller/src/ble_adapter.ts)按 20 ms 目标间隔发送，普通帧仍在写入时跳过本次发送 |
| BLE → 控制任务 | [接收器](../firmware/src/comm/command_rx.h)保留最新有效指令。控制任务读取上锁帧前不接受后续解锁覆盖 |
| 传感器 → 控制任务 | [MPU6050 驱动](../firmware/src/drivers/mpu6050.cpp)先按安装角转换到机体 FLU。[主任务](../firmware/src/main.cpp)再转换到 FRD，算法使用重力观测和角速度 |
| 控制任务 → 硬件 | [控制器](../firmware/src/flight/controller.h)计算四路输出，主任务在同一临界区检查心跳并提交 PWM 或停机 |
| 飞控 → 地面站 | Core0 读取快照，生成姿态和电机指令百分比。地面站按上行遥测新鲜度更新仪表 |
| 离线仿真 | `QuadSimulator` 消费控制帧并模拟反馈。简化模型不覆盖真实 BLE、I²C、供电及动力响应 |

## 3. 模块划分（目录结构）

```
轻量无人机/
├── firmware/
│   ├── platformio.ini              # ESP32-S3 Arduino，N16R8 与 N8 两种环境
│   ├── src/
│   │   ├── main.cpp                # 入口：初始化、400Hz 控制与 20Hz 通信任务（已实现，待设备验证）
│   │   ├── config.h                # 硬件引脚、任务周期与心跳阈值（已实现）
│   │   ├── drivers/                # 只负责"读数据/发信号"
│   │   │   ├── mpu6050.*           # 补偿贴装角后输出机体 FLU 比力/角速度
│   │   │   ├── qmc5883p.h/.cpp     # QMC5883P 磁力计驱动（I²C 0x2C，已完成）
│   │   │   ├── motor_out.*         # LEDC 4 路 20kHz（已实现）
│   │   │   ├── vbat.*              # ADC 电池电压（已实现）
│   │   │   └── status_led.*        # 状态灯（已实现）
│   │   ├── flight/                 # 只负责"算控制量"（纯头文件内联，可直接在 PC 单测）
│   │   │   ├── types.h             # 核心物理量结构体定义（已完成）
│   │   │   ├── biquad_lpf.h        # 二阶巴特沃斯低通滤波（已完成）
│   │   │   ├── mahony.h            # Mahony 四元数姿态解算（已完成）
│   │   │   ├── pid.h               # 串级双环 PID 与抗积分饱和（已完成）
│   │   │   ├── mixer.h             # 保均值抗饱和 Quad-X 混控（已完成）
│   │   │   ├── controller.h        # 传感器校准、滤波、姿态与串级控制调度
│   │   │   ├── loop_timing.h       # 控制任务窗口统计
│   │   │   ├── heartbeat.h         # 心跳超时与故障锁存
│   │   │   └── safety.h            # 五态安全状态机与电机总闸门（已完成）
│   │   └── comm/
│   │       ├── command_rx.h        # 序号、时效与停机优先级
│   │       ├── protocol.h          # 13B 控制帧 + 19B 遥测帧 + CRC-8 校验（已完成）
│   │       └── ble_server.h/.cpp   # ESP32-S3 BLE GATT 低延迟服务端与跨核锁（已完成）
│   └── test/                       # verify.mjs 自动发现 test_*.c，另含驱动模拟、日志检查与协议回放
└── controller/                     # 跨平台低延迟蓝牙手柄与地面站（Web Bluetooth + Gamepad + Capacitor）
    ├── index.html                  # 响应式双摇杆与遥测 HUD 面板
    ├── dev_server.mjs              # 零依赖 Node.js 极速开发服务器
    ├── src/
    │   ├── protocol.ts             # 与 protocol.h 严格字节对齐的编码/解码与摇杆死区/Expo 数学库
    │   ├── ble_adapter.ts          # Web/原生 BLE 适配、通信诊断与仿真入口
    │   ├── joystick.ts             # Mode 2 多点触控虚拟摇杆 + 实体手柄 Gamepad 轮询
    │   ├── flight_logic.ts         # 坐标转换、输入安全与简化交互仿真
    │   └── main.ts                 # UI 绑定、安全联锁与遥测渲染
    └── test/
        ├── verify_protocol.mjs     # 协议、CRC 与摇杆曲线
        ├── verify_controller.mjs   # 输入、安全与异步生命周期
        ├── verify_ble.mjs          # 模拟 BLE 写入故障、遥测统计与会话切换
        ├── verify_browser.py       # 浏览器交互与模拟 BLE，单独运行
        └── verify_server.mjs       # 开发服务器与目录边界
```

**分层原则**：`drivers` 只管硬件读写，`flight` 只管纯数学控制律，`comm` 负责二进制协议与 BLE 跨核同步；
更换硬件或通信实现时需复核坐标、时序与协议契约。

---

## 4. 数据流（核心结构体，对齐 `types.h` / `safety.h` / `protocol.h`）

```c
// 1. 三维向量（加速度计观测单位 g，角速度单位 rad/s；加计输入采用 FRD 重力观测 -f）
typedef struct {
    float x, y, z;
} Vector3_t;

// 2. 姿态欧拉角（Mahony 解算输出，弧度制 rad）
typedef struct {
    float roll, pitch, yaw;
} EulerAngle_t;

// 3. 飞控内部遥控目标（由 BLE 13B 控制帧解包转换而来）
typedef struct {
    float throttle;         // 油门归一化 0.0 ~ 1.0
    float roll_target;      // 目标横滚角 rad（默认满杆 ±25°，小舵量模式 ±12.5°）
    float pitch_target;     // 目标俯仰角 rad
    float yaw_rate_target;  // 目标偏航角速度 rad/s（满杆 ±180°/s）
    bool  armed;            // 解锁标志：true=请求解锁，false=上锁
} ControlCommand_t;

// 4. 四路电机混控输出（归一化占空比 0.0 ~ 1.0）
typedef struct {
    float m1; // 右前 (CCW)
    float m2; // 右后 (CW)
    float m3; // 左后 (CCW)
    float m4; // 左前 (CW)
} MotorOutput_t;

// 5. 五态安全状态枚举（safety.h）
typedef enum {
    FLIGHT_STATE_LOCKED = 0,   // 上锁待机（上电默认，电机指令为 0）
    FLIGHT_STATE_ARMED,        // 正常解锁飞行
    FLIGHT_STATE_LOWBAT_WARN,  // 一级低压告警（<3.5V，允许飞回）
    FLIGHT_STATE_LOWBAT_LAND,  // 二级严重低压（<3.3V，强制回平并限油门 ≤25%，下降速度未知）
    FLIGHT_STATE_FAILSAFE      // 故障急停锁死（失联 >500ms、极端倾角或救机超时，需拨回上锁复位）
} FlightState_t;
```

### 4.1 二进制空中通信协议（`protocol.h`，小端序 1 字节对齐）

[固件协议](../firmware/src/comm/protocol.h)与[地面站协议](../controller/src/protocol.ts)共用以下 UUID。设备名为 `UAV-ESP32S3`。

| 端点 | UUID |
| --- | --- |
| 服务 | `6e400001-b5a3-f393-e0a9-e50e24dcca9e` |
| 控制写入 | `6e400002-b5a3-f393-e0a9-e50e24dcca9e` |
| 遥测通知 | `6e400003-b5a3-f393-e0a9-e50e24dcca9e` |

- **下行控制帧 `BleControlPacket_t`（手柄 → 飞控，固定 13 字节，目标 50 Hz Write Without Response）**：
  - `[0..1]` `header`: `0xAA, 0x55`
  - `[2]` `seq` 在 0~255 循环。新连接或间隔超过 500 ms 后先发上锁帧。模 256 前进 1~127 才更新指令和时间戳。重复或乱序的停机帧遇到正在执行的解锁命令时按失联停机。CRC 与序号均不提供身份认证。
  - `[3]` `flags`: `bit0=ARMED`（解锁），`bit1=KILL`（紧急拍停最高优先级），`bit2=HALF_RATE`（新手半舵量）
  - `[4..5]` `throttle`: `uint16_t` `0 ~ 1000`
  - `[6..11]` `roll / pitch / yaw`: `int16_t` `-1000 ~ +1000`（偶数地址自然 2 字节对齐）
  - `[12]` `crc8`: 前 12 字节 `CRC-8 (poly=0x07)` 校验（帧头、长度、CRC 或量程任一越界直接拒收丢弃）
- **上行遥测帧 `BleTelemetryPacket_t`（飞控 → 手柄，固定 19 字节，目标 20 Hz Notify）**：
  - `[0..1]` `header`: `0x55, 0xAA`
  - `[2]` `seq`、`[3]` `state` (`FlightState_t`)、`[4..5]` `vbat_mv` (毫伏)
  - `[6..11]` `roll_deg10 / pitch_deg10 / yaw_deg10` (`0.1°` 精度 `int16_t`)
  - `[12..15]` `motor_pct[4]` (指令占空比 `0~100%`，无转速反馈)、`[16..17]` `loop_us` (控制环耗时微秒)、`[18]` `crc8`

[连接自检](../controller/README.md#连接自检)与实际连接共用 [BLE 环境检查](../controller/src/ble_adapter.ts)。网页检查安全上下文和设备选择接口，原生 App 使用 Capacitor。检查失败时保留现有会话。收到有效遥测后，仪表、通信诊断和解锁判断共用同一接收时间戳。断开后保留的诊断记录不再参与解锁判断。

[通信诊断](../controller/README.md#通信诊断)使用[板端遥测序号](../firmware/src/comm/ble_server.cpp)，与控制帧序号独立。首个有效帧建立基准。后续以 256 为模计算序号差，差值在 1 至 127 时前移基准并累计「差值减一」个缺口。其余差值无法可靠确定前进方向，保持原基准。按板端 20 Hz 目标，连续 6.4 秒以上未收到有效遥测时，下一帧重新建立基准，已有缺口计数保留。

通过解码的遥测均计入接收统计，重复或迟到的帧不能放行或确认新解锁。地面站在长按开始和结束时复查联锁，等待确认时在发送和接收路径核对 1.5 秒截止时刻。飞控报告故障或同时报告上锁和非零电机指令时，地面站撤回待确认的请求。遥测帧没有回显控制帧序号，状态变化无法证明某一帧已送达。

---

## 5. 算法选型（重点）

### 5.1 数字滤波：二阶巴特沃斯低通（LPF，`biquad_lpf.h`）

控制器在姿态解算前对 IMU 数据滤波。实机振动频谱待测。

- 类型：二阶巴特沃斯（Butterworth），通带平坦，存在相位延迟；
- 截止频率：**陀螺仪 80Hz、加速度计 40Hz**；实机调整需同步验证噪声与相位延迟；
- 作用对象：陀螺仪与加速度计三轴均过滤，首拍加计使用实测值预充电；
- 实现：双二阶（biquad）差分方程，支持三轴独立状态。

### 5.2 姿态解算：Mahony 互补滤波（四元数，`mahony.h`）

- 输入：陀螺角速度 + 加速度计重力向量（含加速度模长有效性窗保护 `0.5g < norm_a < 1.5g`）；
- Mahony 每拍更新四元数。控制器的 `fc.attitude` 是 100 Hz 欧拉角缓存，离开怠速首拍、保护介入、校准完成和状态切换时也刷新。逐拍读取姿态应调用 `mahony_to_euler(&fc.ahrs, &attitude)`。Core0 按 20 Hz 从与电机同拍的四元数快照生成遥测。
- 参数：`Kp`（加速度计修正增益）、`Ki`（陀螺零偏积分增益，带积分限幅防发散）；
- 相对欧拉角互补滤波的优势：四元数更新避免欧拉角积分奇异，输出欧拉角仍有表示限制。

### 5.3 控制器：串级 PID（`pid.h`）

```
角度设定 ─▶[外环 100Hz]─▶ 目标角速度 ─▶[内环 400Hz]─▶ 力矩 ─▶ 混控
              ▲                              ▲
          当前角度                       陀螺角速度
```

- Roll/Pitch 使用角度外环与角速度内环；Yaw 当前只有角速度环，磁力计航向闭环待实现；
- PID 自身限幅时冻结同向积分。Quad-X 压缩差动时，撤销该拍沿受限力矩方向新增的积分，允许反向消除旧积分。该反馈影响后续拍，当前拍沿用已限幅的混控输出。

### 5.4 混控：保均值抗饱和 Quad-X（`mixer.h`）

电机编号与转向（**必须与实物一致**）：

| 电机 | 位置 | 转向 |
|------|------|------|
| M1 | 右前 | CCW |
| M2 | 右后 | CW |
| M3 | 左后 | CCW |
| M4 | 左前 | CW |

```
M1 = T + P - R + Y
M2 = T - P - R - Y
M3 = T - P + R + Y
M4 = T + P + R - Y
```

- **地面怠速**。解锁后油门不超过 5% 时重置 PID，四路指令均为 12%。上锁与故障停机优先。
- **飞行闭环**。从 5% 到 15% 油门逐渐引入姿态力矩。进入混控的基础油门上限为 95%。
- **保平均占空比抗饱和**：输出越界时，围绕四路平均值等比例缩小差动，再钳位到 `[0,1]`。差动比例保持，但力矩幅值会减小；平均占空比不等同平均推力。随后映射到 `[0.12,1]` 怠速范围，最后通过安全闸门。

### 5.5 输出：LEDC PWM

- 频率 **20kHz**，分辨率 10bit（0–1023）；
- 每路独立占空比，输出前经 `safety_apply_motor_gate()` 总闸门把关。

### 5.6 安全逻辑（五态状态机，`safety.h`）

| 保护 | 触发 | 动作 |
|------|------|------|
| 解锁联锁 | `LOCKED` 态请求解锁 | 先收到并处理上锁帧，拒绝解锁后需重新上锁。控制帧未超时、原始与滤波电压均 ≥3.5V，原始值 ≤4.50V、油门 ≤5%、陀螺已校准、IMU 本拍有效且重力观测和估计倾角均 ≤60° |
| 失联保护 | BLE 报告断开，或 >500ms 无有效控制帧 | 已解锁时锁存 `FLIGHT_STATE_FAILSAFE` 并停机；重连后收到有效上锁帧才可复位 |
| IMU 失效 | 连续无效 40 拍或无效拍累计实测周期达到 100 ms，先到者生效 | 解锁时锁存 FAILSAFE。缺测轴组冻结滤波器，陀螺失效时冻结内环积分，恢复首拍禁用微分 |
| 倾角分级保护 | 400 Hz 直接计算单位四元数投影 `1 - 2(q1² + q2²)`，等价于 `cos(roll) × cos(pitch)` | 飞行油门下 >60° 归零目标、限油门 45%，回到 ≤45° 退出救机。320 拍未恢复、>110°、姿态无效或怠速时 >60°，锁存 FAILSAFE 停机 |
| 一级低压告警 | 滤波电压 `<3.5V` 且未锁存严重低压 | 切入 `FLIGHT_STATE_LOWBAT_WARN`，地面站告警，保留操控权以便飞回 |
| 二级严重低压 | 滤波电压 `<3.3V` | 切入 `FLIGHT_STATE_LOWBAT_LAND`，锁存回平并限油门 `≤25%`；无高度反馈，不保证受控下降速度 |
| 电机总闸门 | `safety_apply_motor_gate` | 只要处于 `LOCKED` 或 `FAILSAFE`，混控后无条件将四路输出置为 `0.0f` |
| 控制任务故障 | 等待定时通知超时或心跳间隔超过 200 ms | 停机并锁存。复位要求新鲜上锁指令、单次通知、IMU 正常及采样间隔在允许范围内 |
| 地面站急停 | 操作者触发或输入保护触发 | 地面站 `KILL` 通过 BLE 尝试连发 3 帧，依赖链路。GPIO10 预留，固件未接入，台架需另备独立断电措施 |

---

## 6. FreeRTOS 任务与回调（双核）

`esp_timer` 使用 `ESP_TIMER_TASK` 分发回调并通知控制任务。事件回调按到包触发，50 Hz 是地面站发送目标。

| 任务 | 核 | 频率 | 职责 |
|------|----|------|------|
| `vControlTask` | **Core1** | **400Hz** | ADC → IMU 读取及贴装补偿 → 取时 → FLU 转 FRD → 取最近 BLE 指令 → LPF → Mahony → `safety_update_tilt` → 串级 PID → Quad-X → 怠速映射和安全闸门 → 锁外换算占空比 → 锁内判心跳并提交 PWM |
| （外环，在控制任务内分频） | Core1 | **100Hz** | 每 4 拍执行一次。离开怠速、进入大倾角回平或低压迫降时立即重算 |
| `vCommTask` | **Core0** | **20 Hz** | 处理重广播、检查控制心跳、发送 19 B 遥测通知，约每 2 秒输出诊断 |
| 状态灯（在 `vCommTask` 内） | Core0 | 20Hz 刷新 | 根据状态输出不同闪烁频率 |

---

## 7. 调试与验证

- [统一复核命令](ERRATA.md#5-复核命令)覆盖固件桌面回归、地面站测试与两种板型构建。浏览器交互测试单独运行。
- [台架记录](BENCH.md)区分主机基准和板端日志。400 Hz 与 100 Hz 是名义执行频率，无法据此得出物理闭环带宽比。
- PID 为初值。缺少推力、电压、振动和动态响应数据前，不能确认实机稳定性。

## 8. 本期目标与后续扩展

| 本期（阶段1） | 后续扩展（预留接口/另行加装） |
|---------------|------------------------------|
| MPU6050 姿态 + Mahony + 串级 PID + Quad-X | BMP280 / VL53L1X 定高 |
| 偏航角速度控制 | QMC5883P 航向融合、光流定点 / 定距移动（需位置环） |
| BLE 50Hz 低延迟手柄/地面站手动控制 | 自动航线 / 返航 / 在线 PID 参数无线烧录 |
| 短时小范围悬停（允许漂移） | 高精度定点（UWB / 光流） |

---

## 9. 硬件接口

### 9.1 板型与物料

[定稿 XLSX 与工程](../hardware/README.md)中 U32 选型为 N8。使用 `esp32-s3-devkitc-1-n8` 构建，N16R8 沿用默认环境 `esp32-s3-devkitc-1`。两者均需核实 RGB 引脚和安装方向。

### 9.2 引脚分配

[U32 焊盘与网络表](HARDWARE_PIN_AND_FIRMWARE_CHANGES.md)列出物理脚、GPIO 与芯片方向。[固件引脚](../firmware/src/config.h)和[环境覆盖项](../firmware/platformio.ini)共同决定实际配置。M1–M4 依次使用 GPIO1、2、6、4。GPIO8/9 用于 SDA/SCL，GPIO5 采集电压。GPIO10/11 均未启用。

### 9.3 电源树

```text
J1 VBAT ┬─ H1–H4 电机支路（AO3400A 低边开关）
        ├─ MT3608 → +5V ┬─ P1 姿态模块
        │               └─ U32 开发板 → 3V3 → P2 预留模块
        └─ R3/R4 分压 → VBAT_ADC → GPIO5
```

C1（470 µF）在 VBAT 侧。+5V 使用 C5/C6，3V3 使用 C8/C9。采样端有 C10，D7 的实装状态待确认。详细连接与 USB 供电限制见[原理图核对](EDA_SCHEMATIC_GUIDE.md)。

## 10. 当前进度

按[工作计划](WORKPLAN.md)进行实物交接和[无桨验收](BENCH.md)。尚无实机验证结论。
