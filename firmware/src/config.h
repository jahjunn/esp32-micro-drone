#pragma once

/*
 * config.h —— ESP32-S3 N8 / N16R8 引脚与任务周期配置
 *
 * 【硬件红线注意】：
 *   - 两套环境均保留 GPIO26~32 和 GPIO35~37，避免与 Flash 或 N16R8 的 OPI PSRAM 冲突；
 *   - GPIO19/20 为原生 USB D-/D+，GPIO43/44 为 UART0，严禁用于电机 PWM。
 */

// 只标识本项目的编译配置，不能据此判断实物型号或板载灯引脚。
#ifdef BOARD_HAS_PSRAM
#define UAV_BUILD_TARGET "N16R8"
#else
#define UAV_BUILD_TARGET "N8"
#endif

// ==================== 1. 电机 PWM 引脚与 LEDC 参数 (Low-Side AO3400) ====================
#define PIN_MOTOR_M1          1       // 右前 (CCW) — LEDC CH0
#define PIN_MOTOR_M2          2       // 右后 (CW)  — LEDC CH1
#define PIN_MOTOR_M3          6       // 左后 (CCW) — LEDC CH2，v9 原理图 M3_PWM
#define PIN_MOTOR_M4          4       // 左前 (CW)  — LEDC CH3

#define LEDC_CH_M1            0
#define LEDC_CH_M2            1
#define LEDC_CH_M3            2
#define LEDC_CH_M4            3

#define MOTOR_PWM_FREQ_HZ     20000U  // 20 kHz 高频有刷 PWM（超越人耳听觉，消啸叫且减小纹波）
#define MOTOR_PWM_RES_BITS    10U     // 10-bit 分辨率：0 ~ 1023
#define MOTOR_PWM_MAX_DUTY    ((1U << MOTOR_PWM_RES_BITS) - 1U)

// ==================== 2. I2C 传感器总线 (MPU6050 + QMC5883P) ====================
#define PIN_I2C_SDA           8
#define PIN_I2C_SCL           9
#define I2C_CLOCK_HZ          400000U // 400 kHz Fast Mode
#define I2C_TIMEOUT_MS        5U      // 超时保护：防 I2C 瞬态挂死拖拽 400Hz 控制环

#define MPU6050_I2C_ADDR      0x68    // AD0 接地默认地址

// 俯视，芯片 +X 相对机头顺时针旋转的角度。12-13 定稿 P1 为 90°，旧安装为 0°。
#ifndef MPU6050_MOUNT_CW_DEG
#define MPU6050_MOUNT_CW_DEG  90
#endif
#if MPU6050_MOUNT_CW_DEG != 0 && MPU6050_MOUNT_CW_DEG != 90
#error "Unsupported MPU6050 mount. Check the direction of the +X and +Y axes."
#endif

// ==================== 3. 电源电压采集 (1S LiPo 100k / 100k 分压) ====================
#define PIN_VBAT_ADC          5       // GPIO5 = ADC1_CH4（分压 + 100nF 退耦电容）
#define VBAT_DIVIDER_RATIO    2.0f    // 分压比 (Rtop + Rbot) / Rbot；可按实测万用表微调（如 2.02f）

// ==================== 4. 板载 WS2812 状态灯 ====================
#ifndef PIN_STATUS_LED
#define PIN_STATUS_LED        48      // 初版 DevKitC-1，v1.1 在 build_flags 中指定 -DPIN_STATUS_LED=38
#endif
#if PIN_STATUS_LED != 48 && PIN_STATUS_LED != 38
#error "Check DevKitC-1 onboard RGB pin (48 or 38)"
#endif

// ==================== 5. FreeRTOS 双核与调度频率 ====================
#define UAV_CORE_COMM         0       // Core0：BLE GATT + 遥测推送 + 状态灯
#define UAV_CORE_CTRL         1       // Core1：400Hz 实时惯导采样 + 串级 PID + 混控 PWM

#define CTRL_LOOP_PERIOD_US        2500ULL // 400 Hz = 2500 us 硬件高精度周期定时器
#define CTRL_HEARTBEAT_TIMEOUT_MS  200U    // [F-01] Core1 控制环心跳超时阈值：200 ms (= 80 个控制拍)

#define TELEM_TASK_PERIOD_MS       50U     // Core0 遥测上行频率：20 Hz

// ==================== 6. 串口调试配置 ====================
#define SERIAL_BAUD_RATE      115200UL
