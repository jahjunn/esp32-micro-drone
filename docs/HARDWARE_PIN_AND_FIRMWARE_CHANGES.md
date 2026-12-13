# 2026-12-13 飞控硬件定稿说明与固件引脚修改清单

> **对应定稿工程**：[`ProPrj_飞控_2026-12-13.epro2`](../ProPrj_飞控_2026-12-13.epro2)（内含完整原理图与 PCB）  
> **对应 BOM 清单**：[`BOM_Board1_Schematic1_2026-12-13.xlsx`](../BOM_Board1_Schematic1_2026-12-13.xlsx)

---

## 一、固件侧必须修改的 2 处 P0 变更（首飞前必改）

### 1. M3 电机 PWM 引脚变更：`GPIO3` → `GPIO6`
- **现状问题**：当前固件 [`firmware/src/config.h`](../firmware/src/config.h#L14) 定义为 `#define PIN_MOTOR_M3 3`，但最新原理图与 PCB 已将 `M3_PWM` 连接至 `U32.6`（**`GPIO6`**），`GPIO3` 为悬空状态（避开 Strapping 引脚）。
- **修改位置**：`firmware/src/config.h` 第 14 行
- **修改内容**：
  ```c
  // 修改前：
  #define PIN_MOTOR_M3          3       // 左后 (CCW) — LEDC CH2

  // 修改后：
  #define PIN_MOTOR_M3          6       // 左后 (CCW) — LEDC CH2 (硬件实连 U32.6 / GPIO6)
  ```

### 2. GY-521（MPU6050）安装朝向差 90° 顺时针偏转，需更新轴映射
- **现状问题**：PCB 上 `P1`（GY-521）为避让电池座 `J1` 通孔针脚，已调整为 `rot = 0°`（芯片朝上、排针在 `-Y` 侧、本体向 `+Y` 延伸）。此时传感器丝印 **`+X` 朝向机身右侧（FRD `+Y`）、`+Y` 朝向机头前方（FRD `+X`）、`+Z` 朝上（FRD `-Z`）**，比 [`firmware/src/flight/controller.h`](../firmware/src/flight/controller.h#L211-L222) 原假设的 FLU 坐标系顺时针旋转了 90°。
- **修改位置**：`firmware/src/flight/controller.h` `controller_map_flu_to_frd()`（第 211–222 行）
- **修改内容**（已按右手 FRD 坐标系验算）：
  ```c
  gyro_frd->x  =  gyro_raw.y;
  gyro_frd->y  =  gyro_raw.x;
  gyro_frd->z  = -gyro_raw.z;

  accel_frd->x = -accel_raw.y;
  accel_frd->y = -accel_raw.x;
  accel_frd->z =  accel_raw.z;
  ```
  > 注：平放静止时 `accel_raw = {0, 0, +1g}`，转换后 `accel_frd = {0, 0, +1g}`，符合 Mahony 重力观测 `-f` 约定。

---

## 二、最新硬件全引脚映射表（已与 `.epro2` 100% 核对）

| 功能 | 网络名 | DevKitC 物理脚 | ESP32-S3 GPIO | 备注 |
|---|---|---|---|---|
| 右前电机 M1 (CCW) | `M1_PWM` | `U32.39` | **`GPIO1`** | 经 `R_G1 (100Ω)` 驱动 `Q1` |
| 右后电机 M2 (CW) | `M2_PWM` | `U32.38` | **`GPIO2`** | 经 `R_G2 (100Ω)` 驱动 `Q2` |
| 左后电机 M3 (CCW) | `M3_PWM` | `U32.6` | **`GPIO6`** | **原代码为 GPIO3，务必改为 GPIO6** |
| 左前电机 M4 (CW) | `M4_PWM` | `U32.4` | **`GPIO4`** | 经 `R_G4 (100Ω)` 驱动 `Q4` |
| 电池电压采样 | `VBAT_ADC` | `U32.5` | **`GPIO5`** | `100k / 100k` 分压（`ADC1_CH4`） |
| I2C 数据线 | `I2C_SDA` | `U32.14` | **`GPIO8`** | 连接 `P1`（MPU6050）与 `P2`（QMC5883P） |
| I2C 时钟线 | `I2C_SCL` | `U32.15` | **`GPIO9`** | 连接 `P1` 与 `P2` |
| IMU 中断（预留） | `IMU_INT` | `U32.19` | **`GPIO11`** | 连接 `P1.8 (INT)`，当前软件轮询未启用 |
| 5V 供电输入 | `+5V` | `U32.21` | `5V` | 由板载 `U1 (MT3608)` 升压至 `5.10V` 供电 |
| 3.3V 参考输出 | `3V3` | `U32.1 / U32.2` | `3V3` | 给 `P2`（GY-271）供电 |

---

## 三、烧录与装机调试注意事项

1. **核对开发板 Flash/PSRAM 型号与 RGB 灯引脚**：
   - BOM 中 `U32` 选型为 `ESP32-S3-DEVKITC-1-N8`（RGB 灯在 `GPIO38`），而当前 `firmware/platformio.ini` 配置为 `N16R8`（16MB + OPI PSRAM）、`config.h` 第 39 行 `PIN_STATUS_LED` 为 `48`。烧录前请以手头实物开发板型号为准同步 `platformio.ini` 与 `PIN_STATUS_LED`。
2. **`D7`（`SMF3.3A`）首版建议空贴（DNP）**：
   - `VBAT_ADC` 分压电阻为 `100k/100k`（等效内阻 `50kΩ`），`SMF3.3A` 反向漏电流可能拉低采样电压并误触发单向锁存低压迫降（`<3.30V`）。首版调试建议先不焊 `D7`。
3. **电源安全**：
   - 首次插 1S 电池前务必用万用表确认 `J1` 线序（`Pin1 = VBAT`、`Pin2 = GND`）；
   - 板载 `+5V` 无防倒灌二极管，未确认 DevKitC-1 开发板自身 USB 口带防倒灌二极管前，**禁止同时插 USB 线与电池**。
4. **传感模块装配**：
   - `P1`（GY-521）与 `P2`（GY-271）均为**芯片朝上**安装；若实物 `P2` 本体朝 `-Y` 延伸与 `P1` 在 XY 平面有重叠，可将其中一块使用加高排母错开高度。
