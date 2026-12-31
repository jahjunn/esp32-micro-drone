/*
 * main.cpp —— ESP32-S3 轻量四轴飞控双核主程序入口
 *
 * 【双核职责分工（FreeRTOS）】：
 *   - Core1（UAV_CORE_CTRL = 1，优先级 5）：
 *       由 400Hz (2500 us) esp_timer 高精度周期唤醒 vControlTask：
 *       读电压和 MPU6050 (FLU) -> 实测采样间隔 dt (C-03) -> FLU->FRD 映射 -> 读 BLE 最新指令
 *       -> controller_step_dt (80Hz/40Hz LPF + Mahony + safety + 100Hz/400Hz 串级 PID + Quad-X + 怠速)
 *       -> 20kHz 10-bit LEDC 电机输出。
 *   - Core0（UAV_CORE_COMM = 0，优先级 2）：
 *       运行 BLE GATT 服务端回调，并以 20Hz 运行 vCommTask 推送 19B 遥测、刷新 WS2812 状态灯 (E-03) 与串口诊错。
 */

#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include "esp_err.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "config.h"
#include "flight/controller.h"
#include "flight/heartbeat.h"
#include "flight/loop_timing.h"
#include "comm/protocol.h"
#include "comm/ble_server.h"
#include "drivers/mpu6050.h"
#include "drivers/motor_out.h"
#include "drivers/vbat.h"
#include "drivers/status_led.h"

#ifndef RAD_TO_DEG
#define RAD_TO_DEG 57.2957795130823208768f
#endif

// ==================== Core1 -> Core0 跨核零阻塞遥测快照 ====================
typedef struct {
    FlightState_t state;
    float         vbat_v;
    float         q0, q1, q2, q3;
    MotorOutput_t motors;
    uint16_t      loop_us;
    bool          calibrating;
    bool          imu_ok;
    Vector3_t     gyro_bias;
} SharedTelem_t;

static portMUX_TYPE      s_telem_mux       = portMUX_INITIALIZER_UNLOCKED;
static LoopTiming_t      s_timing_window   = {}; // protected by s_telem_mux
static SharedTelem_t     s_telem_snap      = {
    FLIGHT_STATE_LOCKED, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, {}, 0U, true, false, {}
};

static FlightController_t s_fc;
static bool               s_imu_boot_ok       = false;
static TaskHandle_t       s_ctrl_task         = nullptr;
// 心跳、故障锁存与四路 PWM 更新共用此锁，防止两核交错写入恢复推力。
// Arduino 2.0.17 的 ledcWrite 调 IDF 4.4.7 set/update_duty，内部有 LEDC 自旋锁。
// 电机通道独占，禁止接入 fade（可能等待信号量）。仅在任务上下文提交。
static portMUX_TYPE       s_motor_mux = portMUX_INITIALIZER_UNLOCKED;
static uint32_t           s_ctrl_heartbeat_ms = 0U;
static bool               s_ctrl_fault = false;

// ==================== 400Hz 硬件周期定时器回调（消除 FreeRTOS 1ms tick 截断误差） ====================
static void ctrl_timer_cb(void *arg) {
    (void)arg;
    if (s_ctrl_task != nullptr) {
        xTaskNotifyGive(s_ctrl_task);
    }
}

// ==================== Core1: 400Hz 实时惯导采样与飞行控制主循环 ====================
static void vControlTask(void *pvParameters) {
    (void)pvParameters;

    int64_t prev_wake_us = 0;
    int64_t prev_sample_us = 0;

    for (;;) {
        // 阻塞等待精确 2500 us 周期信号，空闲 CPU 期间释放给 Core1 IDLE（保障 Watchdog 喂狗）
        uint32_t notifications = ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(10));

        int64_t now_us = esp_timer_get_time();
        int64_t period_us = prev_wake_us ? now_us - prev_wake_us : -1;
        prev_wake_us = now_us;

        // 读取 1S 分压电池电压 [V]
        float vbat_v = vbat_read_volts();
        int64_t adc_end_us = esp_timer_get_time();

        // 3. 若启动阶段 MPU6050 硬件失联，严禁输出任何电机 PWM 并锁死报错
        if (!s_imu_boot_ok) {
            portENTER_CRITICAL(&s_motor_mux);
            motor_out_stop_all();
            s_ctrl_heartbeat_ms = (uint32_t)millis();
            portEXIT_CRITICAL(&s_motor_mux);
            uint32_t exec_us = timing_us(esp_timer_get_time() - now_us);
            VbatSample_t vbat_status = vbat_classify(vbat_v);
            portENTER_CRITICAL(&s_telem_mux);
            vbat_record(&s_timing_window.vbat, vbat_status);
            s_telem_snap.state       = FLIGHT_STATE_FAILSAFE;
            s_telem_snap.vbat_v      = vbat_v;
            s_telem_snap.motors      = { 0.0f, 0.0f, 0.0f, 0.0f };
            s_telem_snap.loop_us     = loop_timing_record(&s_timing_window, period_us, exec_us, notifications);
            loop_timing_stages(&s_timing_window, timing_us(adc_end_us - now_us), 0, 0, 0,
                               false, CTRL_LOOP_PERIOD_US);
            s_telem_snap.calibrating = false;
            s_telem_snap.imu_ok      = false;
            portEXIT_CRITICAL(&s_telem_mux);
            continue;
        }

        // 4. 驱动已按贴装方向输出机体 FLU，再映射为飞控标准 FRD 右手系
        Vector3_t gyro_flu  = { 0.0f, 0.0f, 0.0f };
        Vector3_t accel_flu = { 0.0f, 0.0f, 0.0f };
        Vector3_t gyro_frd  = { NAN,  NAN,  NAN  };
        Vector3_t accel_frd = { NAN,  NAN,  NAN  };

        bool read_ok = mpu6050_read(&gyro_flu, &accel_flu, Wire, MPU6050_I2C_ADDR);
        int64_t sample_us = esp_timer_get_time();
        // 总线耗时计入本拍，避免慢读故障延后一拍才计时。首拍没有历史样本。
        uint32_t sample_interval_us = prev_sample_us ? timing_us(sample_us - prev_sample_us)
                                                     : CTRL_LOOP_PERIOD_US;
        float dt_sec = (float)sample_interval_us * 1e-6f;
        prev_sample_us = sample_us;
        // 单拍短暂 I2C 干扰传入 NAN，交由 controller.h NaN 防火墙保护滤波器不中毒；
        // 间歇与连续坏帧由 controller 统一处理，保留飞手真实 armed 输入。
        if (read_ok) controller_map_flu_to_frd(gyro_flu, accel_flu, &gyro_frd, &accel_frd);

        // 在可能阻塞的传感器读取之后取指令，及时处理期间到达的停机或超时。
        ControlCommand_t cmd;
        uint32_t cmd_age_ms;
        ble_comm_get_command(&cmd, &cmd_age_ms);

        // 5. 执行 400Hz 串级飞控步进（含 C-03 实测 dt 安全钳位）
        MotorOutput_t motors = { 0.0f, 0.0f, 0.0f, 0.0f };
        FlightState_t state  = controller_step_dt(
            &s_fc, gyro_frd, accel_frd, cmd, vbat_v, cmd_age_ms, dt_sec, &motors
        );

        int64_t control_end_us = esp_timer_get_time();
        // 6. 浮点转换移出跨核临界区。心跳判定与四路提交仍在同一把锁内。
        bool imu_runtime_ok = !controller_imu_fault(&s_fc);
        bool enabled = imu_runtime_ok && state != FLIGHT_STATE_LOCKED && state != FLIGHT_STATE_FAILSAFE;
        MotorDuty duty = enabled ? motor_out_prepare(motors) : MotorDuty{};
        bool healthy_disarm = !cmd.armed && cmd_age_ms <= SAFETY_TIMEOUT_MS &&
                              notifications == 1U && read_ok && imu_runtime_ok &&
                              dt_sec >= 0.5f * CTRL_DT && dt_sec <= 1.5f * CTRL_DT;
        portENTER_CRITICAL(&s_motor_mux);
        uint32_t output_ms = (uint32_t)millis();
        s_ctrl_fault = heartbeat_fault_latched(s_ctrl_fault || notifications == 0U,
                                               s_ctrl_heartbeat_ms, output_ms,
                                               CTRL_HEARTBEAT_TIMEOUT_MS, healthy_disarm);
        bool fault = s_ctrl_fault;
        if (fault || !enabled) motor_out_stop_all();
        else motor_out_commit(duty);
        s_ctrl_heartbeat_ms = output_ms;
        portEXIT_CRITICAL(&s_motor_mux);
        if (fault) {
            s_fc.safety.state = state = FLIGHT_STATE_FAILSAFE;
            controller_reset_pids(&s_fc);
        }
        if (fault || !enabled) motors = {};

        int64_t end_us = esp_timer_get_time();
        uint32_t exec_us = timing_us(end_us - now_us);
        uint32_t adc_us = timing_us(adc_end_us - now_us);
        uint32_t imu_us = timing_us(sample_us - adc_end_us);
        uint32_t control_us = timing_us(control_end_us - sample_us);
        uint32_t output_us = timing_us(end_us - control_end_us);

        // 7. 原子发布最新遥测快照给 Core0
        portENTER_CRITICAL(&s_telem_mux);
        vbat_record(&s_timing_window.vbat, s_fc.vbat_status);
        if (s_fc.cal_accel_motion) s_timing_window.cal_accel_restarts++;
        s_telem_snap.state       = state;
        s_telem_snap.vbat_v      = s_fc.vbat_filtered;
        s_telem_snap.q0          = s_fc.ahrs.q0;
        s_telem_snap.q1          = s_fc.ahrs.q1;
        s_telem_snap.q2          = s_fc.ahrs.q2;
        s_telem_snap.q3          = s_fc.ahrs.q3;
        s_telem_snap.motors      = motors;
        s_telem_snap.loop_us     = loop_timing_record(&s_timing_window, period_us, exec_us, notifications);
        loop_timing_stages(&s_timing_window, adc_us, imu_us, control_us, output_us,
                           read_ok, sample_interval_us);
        // 零偏仅在开机校准完成时改变，随同一拍的校准标志一起发布。
        if (s_telem_snap.calibrating && s_fc.gyro_calibrated) {
            s_telem_snap.gyro_bias = s_fc.gyro_bias;
        }
        s_telem_snap.calibrating = controller_is_calibrating(&s_fc);
        s_telem_snap.imu_ok      = imu_runtime_ok;
        portEXIT_CRITICAL(&s_telem_mux);

    }
}

// ==================== Core0: 20Hz BLE 遥测推送 + 状态灯 + 串口调试任务 ====================
static void vCommTask(void *pvParameters) {
    (void)pvParameters;

    TickType_t last_wake     = xTaskGetTickCount();
    bool       logged_cal    = false;
    uint32_t   diag_div      = 0U;
    uint32_t   window_id     = 0U;

    for (;;) {
        portENTER_CRITICAL(&s_motor_mux);
        s_ctrl_fault = heartbeat_fault_latched(s_ctrl_fault, s_ctrl_heartbeat_ms,
                                               (uint32_t)millis(), CTRL_HEARTBEAT_TIMEOUT_MS, false);
        bool ctrl_alive = !s_ctrl_fault;
        if (!ctrl_alive) {
            motor_out_stop_all(); // 控制拍停摆 -> 强制硬件断桨，防止 LEDC 锁死最后占空比定速飞走
        }
        portEXIT_CRITICAL(&s_motor_mux);

        // [F-03] 2. 安全处理 BLE 断连后的延迟重广播（运行在 Core0 任务上下文，远离 GATT 回调）
        ble_comm_poll();

        bool report_due = ++diag_div >= 40U;
        SharedTelem_t snap;
        LoopTiming_t timing;
        portENTER_CRITICAL(&s_telem_mux);
        snap = s_telem_snap;
        if (report_due) {
            timing = s_timing_window;
            s_timing_window = {};
        }
        portEXIT_CRITICAL(&s_telem_mux);

        if (!ctrl_alive) {
            snap.state  = FLIGHT_STATE_FAILSAFE;
            snap.motors = { 0.0f, 0.0f, 0.0f, 0.0f };
            snap.imu_ok = false;
        }

        BleCommStats_t ble_stats;
        ble_comm_get_stats(&ble_stats);

        // 3. 刷新板载 WS2812 五态安全/校准灯语 (E-03 可观测性)
        status_led_update(snap.state, snap.calibrating, ble_stats.connected, snap.imu_ok);

        // 4. 从同拍四元数生成最新遥测，避免使用上次外环缓存。
        // BLE 和串口共用同拍姿态。未连接时只在串口报告拍转换四元数。
        EulerAngle_t attitude{};
        if (ble_stats.connected || report_due) {
            mahony_quat_to_euler(snap.q0, snap.q1, snap.q2, snap.q3, &attitude);
            if (ble_stats.connected) {
                ble_comm_send_telemetry(snap.state, snap.vbat_v, attitude, snap.motors, snap.loop_us);
            }
        }

        // 5. 首次完成开机陀螺仪静止校准时串口提示
        if (!logged_cal && snap.imu_ok && !snap.calibrating) {
            logged_cal = true;
            Serial.printf("[CAL] Gyro calibration OK! Bias FRD (rad/s): X=%.4f Y=%.4f Z=%.4f\n",
                          snap.gyro_bias.x, snap.gyro_bias.y, snap.gyro_bias.z);
        }

        // 6. 每 2 秒 (40 拍 @ 20Hz) 串口打印一次健康状态，方便 USB 台架联调
        if (report_due) {
            diag_div = 0U;
            // IDF 的水位单位是字节。扫描放在低频通信任务、所有临界区之外。
            const uint32_t uptime = millis();
            const UBaseType_t ctrl_stack = uxTaskGetStackHighWaterMark(s_ctrl_task);
            const UBaseType_t comm_stack = uxTaskGetStackHighWaterMark(nullptr);
            Serial.printf("[TIMING] samples=%lu period_last_us=%lu period_max_us=%lu exec_max_us=%lu backlog_ticks=%lu wait_timeouts=%lu"
                          " overruns=%lu imu_errors=%lu adc_max_us=%lu imu_max_us=%lu control_max_us=%lu output_max_us=%lu"
                          " dt_clamps=%lu window=%lu uptime_ms=%lu ble=%u rx_ok=%lu"
                          " cal_accel_restarts=%lu ctrl_stack_b=%lu comm_stack_b=%lu vbat_zero=%lu vbat_high=%lu vbat_nonfinite=%lu\n",
                          (unsigned long)timing.samples, (unsigned long)timing.last_period_us,
                          (unsigned long)timing.max_period_us, (unsigned long)timing.max_exec_us,
                          (unsigned long)timing.backlog_ticks, (unsigned long)timing.wait_timeouts,
                          (unsigned long)timing.overruns, (unsigned long)timing.imu_errors,
                          (unsigned long)timing.max_adc_us, (unsigned long)timing.max_imu_us,
                          (unsigned long)timing.max_control_us, (unsigned long)timing.max_output_us,
                          (unsigned long)timing.dt_clamps, (unsigned long)++window_id,
                          (unsigned long)uptime, (unsigned)ble_stats.connected,
                          (unsigned long)ble_stats.rx_ok_count,
                          (unsigned long)timing.cal_accel_restarts,
                          (unsigned long)ctrl_stack, (unsigned long)comm_stack,
                          (unsigned long)timing.vbat.nonpositive, (unsigned long)timing.vbat.high,
                          (unsigned long)timing.vbat.nonfinite);
            if (!ctrl_alive) {
                Serial.println("[ERR] Control timer wait or heartbeat fault latched. Check wait_timeouts. Motors stopped.");
            } else if (!snap.imu_ok) {
                Serial.println("[ERR] MPU6050 disconnected/fault on I2C (GPIO8 SDA / GPIO9 SCL)!");
            } else {
                Serial.printf("[STAT] st=%u cal=%d vbat=%.2fV rpy=(%.1f, %.1f, %.1f) loop=%uus ble=%d rx=%lu/%lu\n",
                              (unsigned)snap.state,
                              snap.calibrating ? 1 : 0,
                              snap.vbat_v,
                              attitude.roll  * RAD_TO_DEG,
                              attitude.pitch * RAD_TO_DEG,
                              attitude.yaw   * RAD_TO_DEG,
                              (unsigned)snap.loop_us,
                              ble_stats.connected ? 1 : 0,
                              (unsigned long)ble_stats.rx_ok_count,
                              (unsigned long)ble_stats.rx_err_count);
            }
        }

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(TELEM_TASK_PERIOD_MS));
    }
}

void setup() {
    // 1. 第一时间安全锁死四路电机 PWM（必须在所有耗时初始化之前执行）
    bool pwm_ok = motor_out_init();
    if (pwm_ok) motor_out_stop_all();

    Serial.begin(SERIAL_BAUD_RATE);
    delay(200);
    Serial.println("\n================ Lightweight UAV Boot (build ESP32-S3-" UAV_BUILD_TARGET ") ================");
    Serial.printf("[BOARD] v9 M1..4=%d,%d,%d,%d SDA=%d SCL=%d IMU=0x%02X VBAT=%d ratio=%.3f RGB=%d IMU_CW=%d build=" UAV_BUILD_TARGET "\n",
                  PIN_MOTOR_M1, PIN_MOTOR_M2, PIN_MOTOR_M3, PIN_MOTOR_M4,
                  PIN_I2C_SDA, PIN_I2C_SCL, MPU6050_I2C_ADDR, PIN_VBAT_ADC,
                  VBAT_DIVIDER_RATIO, PIN_STATUS_LED, MPU6050_MOUNT_CW_DEG);
    if (!pwm_ok) {
        Serial.println("[ERR] LEDC setup failed. Motor pins LOW, BLE and control tasks disabled.");
        return;
    }

    // 2. 初始化板载状态灯与电池电压 ADC
    status_led_init();
    vbat_init();
    (void)vbat_read_volts(); // ADC 首次校准和初始化留在启动阶段

    // 3. 初始化飞控算法核心状态机
    controller_init(&s_fc);

    // 4. 初始化 400kHz I2C 总线与 MPU6050（由 setup() + Core1 独占访问，杜绝双核总线冲突）
    bool bus_ok = Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, I2C_CLOCK_HZ);
    Wire.setTimeOut(I2C_TIMEOUT_MS);

    s_imu_boot_ok = bus_ok && mpu6050_init(Wire, MPU6050_I2C_ADDR);
    if (s_imu_boot_ok) {
        Serial.println("[INIT] MPU6050 OK (DLPF=94Hz, Gyro=+-2000dps, Accel=+-8g)");
    } else {
        Serial.println("[INIT] ERROR: MPU6050 probe failed! Motors locked.");
    }

    // 5. 启动低延迟 BLE GATT 服务端
    ble_comm_init(UAV_BLE_DEVICE_NAME);
    Serial.printf("[INIT] BLE GATT advertising as \"%s\"\n", UAV_BLE_DEVICE_NAME);

    // 6. 创建 Core1 实时控制任务 + Core0 遥测状态灯任务（先初始化心跳基线避免上电瞬间误报超时）
    s_ctrl_heartbeat_ms = (uint32_t)millis();
    ESP_ERROR_CHECK(xTaskCreatePinnedToCore(
        vControlTask,
        "vControlTask",
        4096,
        nullptr,
        5,
        &s_ctrl_task,
        UAV_CORE_CTRL
    ) == pdPASS ? ESP_OK : ESP_ERR_NO_MEM);

    ESP_ERROR_CHECK(xTaskCreatePinnedToCore(
        vCommTask,
        "vCommTask",
        4096,
        nullptr,
        2,
        nullptr,
        UAV_CORE_COMM
    ) == pdPASS ? ESP_OK : ESP_ERR_NO_MEM);

    // 7. 启动 400Hz (2500 us) 高精度周期硬件定时器触发 Core1
    esp_timer_create_args_t timer_args = {};
    timer_args.callback        = &ctrl_timer_cb;
    timer_args.arg             = nullptr;
    timer_args.dispatch_method = ESP_TIMER_TASK;
    timer_args.name            = "ctrl_400hz";
    esp_timer_handle_t ctrl_timer = nullptr;
    ESP_ERROR_CHECK(esp_timer_create(&timer_args, &ctrl_timer));
    ESP_ERROR_CHECK(esp_timer_start_periodic(ctrl_timer, CTRL_LOOP_PERIOD_US));

    Serial.println("[INIT] Dual-core FreeRTOS tasks & 400Hz timer started.");
}

void loop() {
    // 核心业务已分别运行在 Core1 (400Hz) 与 Core0 (20Hz)，主循环休眠释放资源
    vTaskDelay(pdMS_TO_TICKS(1000));
}
