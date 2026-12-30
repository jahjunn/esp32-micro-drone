/*
    controller.h —— 飞控 400Hz 串级控制总指挥
    核心防线：
    1. NaN/Inf 传感器脏数据防火墙（防 I2C 干扰导致 IIR 滤波器与四元数永久中毒）
    2. 陀螺仪开机 200 拍静止校准 + 手抖峰峰值超限自动重测 + 未校准禁止解锁
    3. 电池电压一阶低通滤波（防 PWM 大电流尖峰误触发 LOWBAT_LAND 单向锁存）
    4. 地面怠速静默机制（解锁但油门 <= 5% 时均匀输出 12% 怠速并清积分，防桌面跳舞与 D 项丢失）
    5. 80Hz 陀螺仪 LPF + 40Hz 加速度计 LPF + 400Hz Mahony + 100Hz 外环角度 P + 400Hz 内环角速度 PID
    6. 支持实测循环 dt_sec 输入并安全钳位至 [0.5, 1.5] * CTRL_DT（C-03）
*/
#pragma once

#include <stdint.h>
#include <stdbool.h>
#include <math.h>
#include "types.h"
#include "biquad_lpf.h"
#include "mahony.h"
#include "pid.h"
#include "mixer.h"
#include "safety.h"
#include "voltage.h"

// 控制环路频率与滤波参数定义
#define CTRL_LOOP_HZ              400.0f                         // 名义主控制频率 [Hz]
#define CTRL_DT                   (1.0f / CTRL_LOOP_HZ)          // 名义控制周期：0.0025 [s] (2.5ms)
#define CTRL_OUTER_DIVIDER        4U                             // 外环每 4 拍更新 1 次 (100Hz)
#define CTRL_GYRO_LPF_CUTOFF_HZ   80.0f                          // 陀螺仪二阶巴特沃斯截止频率 [Hz]
#define CTRL_ACCEL_LPF_CUTOFF_HZ  40.0f                          // 加速度计二阶巴特沃斯截止频率 [Hz]
#define CTRL_VBAT_LPF_ALPHA       0.02f                          // 电池电压一阶滤波系数 [无量纲]
#define CTRL_MAX_MIX_THROTTLE     (1.0f - SAFETY_ARM_MAX_THROTTLE) // 0.95 [norm]：满油门保留 5% 差动余量，避免姿态控制失效
#define CTRL_AUTH_FULL_THROTTLE   0.15f                          // [F-06] 油门自 5% 起线性渐入姿态力矩权限，15% 起给满 100% 差动权限

// 陀螺仪开机静止校准参数
#define CTRL_GYRO_CAL_SAMPLES     200U                           // 静止采样 200 拍（400Hz 下为 0.5 秒）
#define CTRL_GYRO_CAL_MOTION_RAD  0.15f                          // 校准期间最大允许峰峰值 [rad/s]
#define CTRL_ACCEL_CAL_SPAN_G     0.20f  // 仅用于开机静止检查的单轴峰峰值初值，待无桨实测复核
// MPU-6050 specification §6.1: initial zero-rate tolerance per axis at 25 °C.
#define CTRL_GYRO_CAL_MAX_BIAS    (20.0f * (float)M_PI / 180.0f)
#define CTRL_IMU_FAILURE_SAMPLES 40U                            // 坏帧加一、好帧减一，连续 40 拍必停
#define CTRL_IMU_FAILURE_US      100000U                        // 慢总线按实测周期累计，不受 PID dt 钳位影响

typedef struct {
    // 传感器三轴二阶巴特沃斯低通滤波器（0:X, 1:Y, 2:Z）
    BiquadLPF_t  gyro_lpf[3];      // 角速度滤波器状态 [rad/s]
    BiquadLPF_t  accel_lpf[3];     // 比力加速度滤波器状态 [g]
    bool         accel_lpf_primed;

    // 陀螺仪静态零偏与在线静止校准状态机 [rad/s]
    Vector3_t    gyro_bias;
    bool         gyro_calibrated;
    uint16_t     cal_count;
    Vector3_t    cal_sum;
    Vector3_t    cal_accel_sum;   // 与静止陀螺窗口同步的 FRD 重力观测
    Vector3_t    cal_accel_min, cal_accel_max;
    bool         cal_accel_motion; // 仅在本拍因加计波动重启校准时置位
    Vector3_t    cal_min;
    Vector3_t    cal_max;

    // 滤波后的安全电池电压 [V]
    float        vbat_filtered;
    VbatSample_t vbat_status;    // 原始采样状态，独立于低压锁存
    bool         arm_rejected;    // 拒绝后必须收到新鲜上锁指令，禁止条件恢复时自行解锁

    // 四元数每拍更新。欧拉角缓存按外环节拍和状态切换刷新，逐拍读数用 mahony_to_euler。
    Mahony_t     ahrs;
    EulerAngle_t attitude;

    // 安全状态机
    Safety_t     safety;

    // 外环 100Hz 角度 P 控制器（输入角度 [rad]，输出目标角速度 [rad/s]）
    PID_t        angle_roll_pid;
    PID_t        angle_pitch_pid;
    Vector3_t    desired_rate;     // 期望三轴角速度 [rad/s]
    float        outer_dt_acc;     // 外环实测累计周期 [s]

    // 内环 400Hz 角速度 PID 控制器（输入角速度 [rad/s]，输出混控力矩 [norm]）
    PID_t        rate_roll_pid;
    PID_t        rate_pitch_pid;
    PID_t        rate_yaw_pid;

    // 节拍计数器
    uint32_t     tick;
    uint16_t     invalid_imu_samples; // 尚未被有效采样抵消的坏帧数
    uint32_t     invalid_imu_us;
} FlightController_t;

static inline bool controller_imu_fault(const FlightController_t *fc) {
    return fc->invalid_imu_samples >= CTRL_IMU_FAILURE_SAMPLES ||
           fc->invalid_imu_us >= CTRL_IMU_FAILURE_US;
}

// 间歇好帧不能清空连续故障历史。慢总线按实际缺测时间累计，一拍健康样本
// 最多抵消一个标称周期，不能用一次长阻塞把此前的缺测时间全部消掉。
static inline void controller_track_imu(FlightController_t *fc, bool valid, float dt_sec) {
    float elapsed = isfinite(dt_sec) && dt_sec > 0.0f ? dt_sec : CTRL_DT;
    uint32_t us = elapsed >= CTRL_IMU_FAILURE_US * 1e-6f
        ? CTRL_IMU_FAILURE_US : (uint32_t)(elapsed * 1e6f + 0.5f);
    if (valid) {
        if (fc->invalid_imu_samples) fc->invalid_imu_samples--;
        const uint32_t nominal_us = (uint32_t)(CTRL_DT * 1e6f + 0.5f);
        if (us > nominal_us) us = nominal_us;
        fc->invalid_imu_us = fc->invalid_imu_us > us ? fc->invalid_imu_us - us : 0U;
    } else {
        if (fc->invalid_imu_samples < CTRL_IMU_FAILURE_SAMPLES) fc->invalid_imu_samples++;
        fc->invalid_imu_us += us;
        if (fc->invalid_imu_us > CTRL_IMU_FAILURE_US) fc->invalid_imu_us = CTRL_IMU_FAILURE_US;
    }
}

// 内部辅助：检查三维向量是否全部为合法有限浮点数（防 NaN / Inf 污染滤波器）
static inline bool controller_vec3_is_finite(Vector3_t v) {
    return isfinite(v.x) && isfinite(v.y) && isfinite(v.z);
}

// 清空全部内外环 PID 积分与微分历史
static inline void controller_reset_pids(FlightController_t *fc) {
    pid_reset(&fc->angle_roll_pid);
    pid_reset(&fc->angle_pitch_pid);
    pid_reset(&fc->rate_roll_pid);
    pid_reset(&fc->rate_pitch_pid);
    pid_reset(&fc->rate_yaw_pid);
    fc->desired_rate.x = 0.0f;
    fc->desired_rate.y = 0.0f;
    fc->desired_rate.z = 0.0f;
    fc->outer_dt_acc   = 0.0f;
}

// 重置陀螺仪校准累加器（开机或检测到手抖时调用）
static inline void controller_reset_gyro_cal(FlightController_t *fc) {
    fc->cal_count = 0U;
    fc->cal_sum.x = 0.0f;
    fc->cal_sum.y = 0.0f;
    fc->cal_sum.z = 0.0f;
    fc->cal_accel_sum.x = fc->cal_accel_sum.y = fc->cal_accel_sum.z = 0.0f;
}

// 飞控总指挥初始化
static inline void controller_init(FlightController_t *fc) {
    for (int i = 0; i < 3; ++i) {
        biquad_init(&fc->gyro_lpf[i],  CTRL_LOOP_HZ, CTRL_GYRO_LPF_CUTOFF_HZ);
        biquad_init(&fc->accel_lpf[i], CTRL_LOOP_HZ, CTRL_ACCEL_LPF_CUTOFF_HZ);
    }

    fc->gyro_bias.x     = 0.0f;
    fc->gyro_bias.y     = 0.0f;
    fc->gyro_bias.z     = 0.0f;
    fc->gyro_calibrated = false;
    fc->cal_accel_motion = false;
    fc->accel_lpf_primed = false;
    controller_reset_gyro_cal(fc);

    fc->vbat_filtered   = 0.0f;
    fc->vbat_status     = VBAT_SAMPLE_OK;
    fc->arm_rejected    = false;

    mahony_init(&fc->ahrs, 2.0f, 0.005f);
    fc->attitude.roll   = 0.0f;
    fc->attitude.pitch  = 0.0f;
    fc->attitude.yaw    = 0.0f;

    safety_init(&fc->safety);

    // 外环 100Hz 角度 P 参数（1 rad 误差 -> 4.5 rad/s 目标角速度，上限 ±5.0 rad/s）
    pid_init(&fc->angle_roll_pid,  4.5f, 0.0f, 0.0f, 0.0f, 5.0f);
    pid_init(&fc->angle_pitch_pid, 4.5f, 0.0f, 0.0f, 0.0f, 5.0f);

    // 内环 400Hz 角速度 PID 初值。内外环实际带宽比目标 2.5~4，待实机辨识。
    // Roll/Pitch 积分限幅 1.20，i_term 上限 0.096，配平能力待测。
    pid_init(&fc->rate_roll_pid,   0.25f, 0.08f, 0.004f, 1.20f, 0.40f);
    pid_init(&fc->rate_pitch_pid,  0.25f, 0.08f, 0.004f, 1.20f, 0.40f);
    pid_init(&fc->rate_yaw_pid,    0.25f, 0.10f, 0.000f, 0.20f, 0.30f);

    controller_reset_pids(fc);
    fc->tick = 0U;
    fc->invalid_imu_samples = 0U;
    fc->invalid_imu_us = 0U;
}

// 手动直接指定陀螺仪零偏 [rad/s] 并标记已校准（供桌面单元测试或预存校准值使用）
static inline void controller_set_gyro_bias(FlightController_t *fc, Vector3_t bias_frd) {
    fc->gyro_bias       = bias_frd;
    fc->gyro_calibrated = true;
}

// 查询飞控当前是否正在等待开机陀螺仪静止校准（供状态灯提示与遥测上报使用）
static inline bool controller_is_calibrating(const FlightController_t *fc) {
    return !fc->gyro_calibrated;
}

static inline bool controller_gravity_valid(float norm_sq) {
    return norm_sq > MAHONY_ACCEL_MIN_G * MAHONY_ACCEL_MIN_G &&
           norm_sq < MAHONY_ACCEL_MAX_G * MAHONY_ACCEL_MAX_G;
}

// 只在校准期间调用。首拍覆盖前一窗口的极值，允许静止倾斜安装。
static inline bool controller_cal_motion(Vector3_t v, bool first, Vector3_t *lo, Vector3_t *hi,
                                         float max_span) {
    if (first) {
        *lo = *hi = v;
        return false;
    }
    if (v.x < lo->x) lo->x = v.x;
    if (v.y < lo->y) lo->y = v.y;
    if (v.z < lo->z) lo->z = v.z;
    if (v.x > hi->x) hi->x = v.x;
    if (v.y > hi->y) hi->y = v.y;
    if (v.z > hi->z) hi->z = v.z;
    return hi->x - lo->x > max_span || hi->y - lo->y > max_span || hi->z - lo->z > max_span;
}

// 单独估计陀螺仪零偏，主控制环通过下方的 IMU 校准入口同步检查重力。
// 返回值：true 表示已完成 200 拍静止校准，false 表示仍在采集中
static inline bool controller_calibrate_gyro_sample(FlightController_t *fc, Vector3_t raw_gyro_frd) {
    if (fc->gyro_calibrated) {
        return true;
    }
    if (!controller_vec3_is_finite(raw_gyro_frd)) {
        controller_reset_gyro_cal(fc);
        return false;
    }

    if (controller_cal_motion(raw_gyro_frd, fc->cal_count == 0U, &fc->cal_min, &fc->cal_max,
                              CTRL_GYRO_CAL_MOTION_RAD)) {
        controller_reset_gyro_cal(fc);
        return false;
    }

    fc->cal_sum.x += raw_gyro_frd.x;
    fc->cal_sum.y += raw_gyro_frd.y;
    fc->cal_sum.z += raw_gyro_frd.z;
    fc->cal_count++;

    if (fc->cal_count >= CTRL_GYRO_CAL_SAMPLES) {
        float inv_n = 1.0f / (float)CTRL_GYRO_CAL_SAMPLES;
        Vector3_t mean = {fc->cal_sum.x * inv_n, fc->cal_sum.y * inv_n, fc->cal_sum.z * inv_n};
        if (fabsf(mean.x) > CTRL_GYRO_CAL_MAX_BIAS || fabsf(mean.y) > CTRL_GYRO_CAL_MAX_BIAS ||
            fabsf(mean.z) > CTRL_GYRO_CAL_MAX_BIAS) {
            controller_reset_gyro_cal(fc);
            return false;
        }
        fc->gyro_bias = mean;
        fc->gyro_calibrated = true;
        return true;
    }
    return false;
}

// 调用前已检查单拍重力窗。零偏和重力共用计数，运动、坏帧或均值异常均重置整个窗口。
static inline void controller_calibrate_imu_sample(FlightController_t *fc, Vector3_t gyro, Vector3_t gravity) {
    if (controller_cal_motion(gravity, fc->cal_count == 0U, &fc->cal_accel_min,
                              &fc->cal_accel_max, CTRL_ACCEL_CAL_SPAN_G)) {
        fc->cal_accel_motion = true;
        controller_reset_gyro_cal(fc);
        return;
    }
    fc->cal_accel_sum.x += gravity.x;
    fc->cal_accel_sum.y += gravity.y;
    fc->cal_accel_sum.z += gravity.z;
    if (fc->cal_count + 1U < CTRL_GYRO_CAL_SAMPLES) {
        controller_calibrate_gyro_sample(fc, gyro);
        return;
    }
    const float inv_n = 1.0f / (float)CTRL_GYRO_CAL_SAMPLES;
    Vector3_t g = {fc->cal_accel_sum.x * inv_n, fc->cal_accel_sum.y * inv_n, fc->cal_accel_sum.z * inv_n};
    if (!controller_gravity_valid(g.x * g.x + g.y * g.y + g.z * g.z)) {
        controller_reset_gyro_cal(fc);
        return;
    }
    if (!controller_calibrate_gyro_sample(fc, gyro)) return;
    mahony_align_gravity(&fc->ahrs, g);
    biquad_reset_to(&fc->accel_lpf[0], g.x);
    biquad_reset_to(&fc->accel_lpf[1], g.y);
    biquad_reset_to(&fc->accel_lpf[2], g.z);
    for (int i = 0; i < 3; ++i) biquad_reset_to(&fc->gyro_lpf[i], 0.0f);
}

// 机体 FLU -> FRD：驱动已补偿安装角。加计额外取反，输出供 Mahony 使用的重力观测 -f。
// 因此 accel_frd 不是原始比力 f：静止平放为 {0,0,+1}，转换结果为 {-ax,+ay,+az}。
//   - gyro_flu  / gyro_frd  : 角速度 [rad/s]
//   - accel_flu : 原始比力 [g]；accel_frd : FRD 重力观测 -f [g]
static inline void controller_map_flu_to_frd(Vector3_t gyro_flu,
                                             Vector3_t accel_flu,
                                             Vector3_t *gyro_frd,
                                             Vector3_t *accel_frd) {
    gyro_frd->x  =  gyro_flu.x;
    gyro_frd->y  = -gyro_flu.y;
    gyro_frd->z  = -gyro_flu.z;

    accel_frd->x = -accel_flu.x;
    accel_frd->y =  accel_flu.y;
    accel_frd->z =  accel_flu.z;
}

// 飞控 400Hz 核心步进函数（支持实测循环周期 dt_sec 传入，内部钳位至 [0.5, 1.5] * CTRL_DT）
//   - raw_gyro_frd  : FRD 角速度 [rad/s]
//   - raw_accel_frd : FRD 重力观测 -f [g]（静止平放 +Z=+1）
//   - vbat_v        : 电池电压 [V]
//   - cmd_age_ms    : 遥控帧距今耗时 [ms]
//   - dt_sec        : 实测本拍控制周期 [s]
//   - out_motors    : 四路归一化占空比输出 [0.0, 1.0]
static inline FlightState_t controller_step_dt(FlightController_t *fc,
                                               Vector3_t raw_gyro_frd,
                                               Vector3_t raw_accel_frd,
                                               ControlCommand_t cmd,
                                               float vbat_v,
                                               uint32_t cmd_age_ms,
                                               float dt_sec,
                                               MotorOutput_t *out_motors) {
    // 【C-03：实测周期 dt 合法性校验与 [0.5, 1.5]*CTRL_DT 安全钳位】
    float dt     = isfinite(dt_sec) ? dt_sec : CTRL_DT;
    float dt_min = 0.5f * CTRL_DT;
    float dt_max = 1.5f * CTRL_DT;
    if (dt < dt_min) dt = dt_min;
    if (dt > dt_max) dt = dt_max;

    // 【防线 1：NaN / Inf 脏传感器数据拦截 + 采样有效性标记 (F-02)】
    bool gyro_valid   = controller_vec3_is_finite(raw_gyro_frd);
    bool accel_valid  = controller_vec3_is_finite(raw_accel_frd);
    bool sample_valid = gyro_valid && accel_valid;
    float accel_norm_sq = raw_accel_frd.x * raw_accel_frd.x +
                          raw_accel_frd.y * raw_accel_frd.y +
                          raw_accel_frd.z * raw_accel_frd.z;
    bool gravity_valid = accel_valid && controller_gravity_valid(accel_norm_sq);
    controller_track_imu(fc, sample_valid, dt_sec);
    // 禁止在 IMU 故障期间解锁；故障恢复也必须由飞手先上锁解除 FAILSAFE。
    if (controller_imu_fault(fc) && cmd.armed) {
        fc->safety.state = FLIGHT_STATE_FAILSAFE;
    }

    // 【防线 2：如果陀螺仪尚未完成开机静止校准，仅采信有效陀螺帧喂入校准器并禁止解锁】
    bool calibrating = !fc->gyro_calibrated;
    fc->cal_accel_motion = false;
    if (calibrating) {
        if (gyro_valid && gravity_valid) {
            controller_calibrate_imu_sample(fc, raw_gyro_frd, raw_accel_frd);
        } else {
            controller_reset_gyro_cal(fc);
        }
    }
    // Gate arming on the current sample as well as the filtered attitude.
    // Leave the true command intact in FAILSAFE so a rejected arm cannot reset it.
    bool arm_requested = cmd.armed;
    fc->vbat_status = vbat_classify(vbat_v);
    bool voltage_valid = fc->vbat_status == VBAT_SAMPLE_OK;
    if (!arm_requested && cmd_age_ms <= SAFETY_TIMEOUT_MS) {
        fc->arm_rejected = false;
    }
    if (arm_requested && fc->safety.state == FLIGHT_STATE_LOCKED &&
        (fc->arm_rejected || calibrating || !sample_valid || !gravity_valid ||
         !voltage_valid || vbat_v < SAFETY_VBAT_WARN_V ||
         raw_accel_frd.z < cosf(SAFETY_MAX_TILT_RAD) * sqrtf(accel_norm_sq))) {
        cmd.armed = false;
    }

    // 【防线 3：电池电压一阶低通滤波（防大电流脉冲毛刺误触发 LOWBAT_LAND 锁存）】
    // 持续错误按断线处理，避免沿用旧高电压。单拍异常仍经过低通。
    float vbat_sample = voltage_valid ? vbat_v : 0.0f;
    if (fc->vbat_filtered <= 0.1f) {
        fc->vbat_filtered = vbat_sample;
    } else {
        fc->vbat_filtered += CTRL_VBAT_LPF_ALPHA * (vbat_sample - fc->vbat_filtered);
    }

    // 开机第 1 拍：直接用首帧加速度预充电 LPF 记忆槽，消除从 0g 爬升到 1g 的冷启动阶跃延迟
    if (accel_valid && !fc->accel_lpf_primed) {
        biquad_reset_to(&fc->accel_lpf[0], raw_accel_frd.x);
        biquad_reset_to(&fc->accel_lpf[1], raw_accel_frd.y);
        biquad_reset_to(&fc->accel_lpf[2], raw_accel_frd.z);
        fc->accel_lpf_primed = true;
    }

    // 【步骤 1：扣除陀螺仪静态零偏，并分别过 80Hz (Gyro) 与 40Hz (Accel) 二阶巴特沃斯低通滤波器】
    // 缺测时冻结对应滤波器，不能用人为的零角速度制造 D 项尖峰。
    Vector3_t gyro_filt = {fc->gyro_lpf[0].y1, fc->gyro_lpf[1].y1, fc->gyro_lpf[2].y1};
    Vector3_t accel_filt = {0.0f, 0.0f, 0.0f};
    if (gyro_valid) {
        gyro_filt.x = biquad_update(&fc->gyro_lpf[0], raw_gyro_frd.x - fc->gyro_bias.x);
        gyro_filt.y = biquad_update(&fc->gyro_lpf[1], raw_gyro_frd.y - fc->gyro_bias.y);
        gyro_filt.z = biquad_update(&fc->gyro_lpf[2], raw_gyro_frd.z - fc->gyro_bias.z);
    }
    // 对齐拍的加计已纳入均值，不重复喂入最后一个样本。
    bool aligned = calibrating && fc->gyro_calibrated;
    if (accel_valid && !aligned) {
        accel_filt.x = biquad_update(&fc->accel_lpf[0], raw_accel_frd.x);
        accel_filt.y = biquad_update(&fc->accel_lpf[1], raw_accel_frd.y);
        accel_filt.z = biquad_update(&fc->accel_lpf[2], raw_accel_frd.z);
    }

    // 【步骤 2：400Hz 更新 Mahony 姿态解算】
    // 地面上锁阶段用高增益 (Kp=10.0) 快速对齐桌面真实水平；解锁飞行后切回标准增益 (Kp=2.0) 抗加减速干扰
    // [F-02] 若本拍采样含 NaN (!sample_valid)，仅靠陀螺仪积分推演，绝不用替代加速度假水平拉偏姿态
    fc->ahrs.kp = (fc->safety.state == FLIGHT_STATE_LOCKED) ? 10.0f : 2.0f;
    bool short_gap = fc->invalid_imu_samples <= CTRL_OUTER_DIVIDER &&
                     fc->invalid_imu_us <= (uint32_t)(CTRL_OUTER_DIVIDER * CTRL_DT * 1e6f);
    if (sample_valid && !aligned) {
        mahony_update_imu(&fc->ahrs, gyro_filt, accel_filt, dt);
    } else if (!sample_valid && (gyro_valid || short_gap)) {
        // 陀螺缺测时最多外推一个外环周期，之后暂停推算，直到重新取得真实角速度。
        mahony_update_gyro_only(&fc->ahrs, gyro_filt, dt);
    }
    // 【步骤 3：每拍直接用单位四元数检查倾角，安全保护不依赖分频后的欧拉角】
    FlightState_t previous = fc->safety.state;
    bool was_recovering = fc->safety.high_tilt_ticks != 0U;
    FlightState_t state = safety_update_tilt(&fc->safety, &cmd, mahony_tilt_cosine(&fc->ahrs),
                                             fc->vbat_filtered, cmd_age_ms);
    if (arm_requested && state == FLIGHT_STATE_LOCKED) {
        fc->arm_rejected = true;
    }
    // 保护归零杆量时，立即替换旧的角速度目标，不能等到下一个外环分频点。
    if ((!was_recovering && fc->safety.high_tilt_ticks != 0U) ||
        (previous != FLIGHT_STATE_LOWBAT_LAND && state == FLIGHT_STATE_LOWBAT_LAND)) {
        pid_reset(&fc->angle_roll_pid);
        pid_reset(&fc->angle_pitch_pid);
        fc->outer_dt_acc = 0.0f;
    }
    bool active = state != FLIGHT_STATE_LOCKED && state != FLIGHT_STATE_FAILSAFE &&
                  cmd.throttle > SAFETY_ARM_MAX_THROTTLE;
    if ((fc->tick % CTRL_OUTER_DIVIDER) == 0U || (active && !fc->angle_roll_pid.has_prev) ||
        previous != state || (calibrating && fc->gyro_calibrated)) {
        mahony_to_euler(&fc->ahrs, &fc->attitude);
    }

    // 【步骤 4：上锁或故障急停态，清空 PID 并将四路电机彻底焊死为 0】
    if (state == FLIGHT_STATE_LOCKED || state == FLIGHT_STATE_FAILSAFE) {
        controller_reset_pids(fc);
        out_motors->m1 = 0.0f;
        out_motors->m2 = 0.0f;
        out_motors->m3 = 0.0f;
        out_motors->m4 = 0.0f;
        fc->tick++;
        return state;
    }

    // 【防线 4：地面怠速静默态（已解锁但油门 <= 5%）】
    if (cmd.throttle <= SAFETY_ARM_MAX_THROTTLE) {
        controller_reset_pids(fc);
        out_motors->m1 = MOTOR_IDLE_DEFAULT;
        out_motors->m2 = MOTOR_IDLE_DEFAULT;
        out_motors->m3 = MOTOR_IDLE_DEFAULT;
        out_motors->m4 = MOTOR_IDLE_DEFAULT;
        safety_apply_motor_gate(&fc->safety, out_motors);
        fc->tick++;
        return state;
    }

    // 【步骤 5：外环 100Hz 角度 P 控制（刚离开怠速的首拍立即执行，随后每 4 拍更新一次）】
    fc->outer_dt_acc += dt;
    if (!fc->angle_roll_pid.has_prev || (fc->tick % CTRL_OUTER_DIVIDER) == 0U) {
        float outer_dt = fc->outer_dt_acc;
        fc->outer_dt_acc = 0.0f;
        fc->desired_rate.x = pid_update_measurement(&fc->angle_roll_pid,
                                                    cmd.roll_target,
                                                    fc->attitude.roll,
                                                    outer_dt);
        fc->desired_rate.y = pid_update_measurement(&fc->angle_pitch_pid,
                                                    cmd.pitch_target,
                                                    fc->attitude.pitch,
                                                    outer_dt);
    }
    // 偏航通道走角速度直通，每拍直接更新目标偏航角速度 [rad/s]
    fc->desired_rate.z = cmd.yaw_rate_target;
    // 失去陀螺时 P 项保持最近一次测量，冻结 I 项，恢复首拍不跨缺口求导。
    float rate_dt = gyro_valid ? dt : 0.0f;

    // 【步骤 6：内环 400Hz 角速度 PID 控制】
    Vector3_t integral_before = {fc->rate_roll_pid.integral, fc->rate_pitch_pid.integral,
                                 fc->rate_yaw_pid.integral};
    float roll_torque  = pid_update_measurement(&fc->rate_roll_pid,
                                                fc->desired_rate.x,
                                                gyro_filt.x,
                                                rate_dt);
    float pitch_torque = pid_update_measurement(&fc->rate_pitch_pid,
                                                fc->desired_rate.y,
                                                gyro_filt.y,
                                                rate_dt);
    float yaw_torque   = pid_update_measurement(&fc->rate_yaw_pid,
                                                fc->desired_rate.z,
                                                gyro_filt.z,
                                                rate_dt);
    if (!gyro_valid) {
        fc->rate_roll_pid.has_prev = false;
        fc->rate_pitch_pid.has_prev = false;
        fc->rate_yaw_pid.has_prev = false;
    }

    // 【步骤 7：油门连续映射 + 差动权限渐入 (F-06) + Quad-X 混控 + 12% 怠速保底 + 电机安全总闸门】
    // 将有效油门 (0.05, 1.0] 线性映射至 (0.0, CTRL_MAX_MIX_THROTTLE]：
    // 既在 5% 处精确衔接 12% 怠速（零跳变），又在 100% 处保留 5% 姿态差动余量
    float norm_thr     = (cmd.throttle - SAFETY_ARM_MAX_THROTTLE) / (1.0f - SAFETY_ARM_MAX_THROTTLE);
    float mix_throttle = clampf(norm_thr, 0.0f, 1.0f) * CTRL_MAX_MIX_THROTTLE;
    float auth         = clampf((cmd.throttle - SAFETY_ARM_MAX_THROTTLE) /
                                (CTRL_AUTH_FULL_THROTTLE - SAFETY_ARM_MAX_THROTTLE),
                                0.0f, 1.0f);
    float scale = mixer_quad_x(mix_throttle, roll_torque * auth, pitch_torque * auth,
                               yaw_torque * auth, out_motors);
    if (scale < 1.0f) {
        pid_limit_mixer_integral(&fc->rate_roll_pid, integral_before.x, roll_torque);
        pid_limit_mixer_integral(&fc->rate_pitch_pid, integral_before.y, pitch_torque);
        pid_limit_mixer_integral(&fc->rate_yaw_pid, integral_before.z, yaw_torque);
    }
    mixer_apply_idle(out_motors, MOTOR_IDLE_DEFAULT);
    safety_apply_motor_gate(&fc->safety, out_motors);

    fc->tick++;
    return state;
}

// 兼容固定 400Hz 周期单拍调用（桌面单元测试及定频仿真入口）
static inline FlightState_t controller_step(FlightController_t *fc,
                                            Vector3_t raw_gyro_frd,
                                            Vector3_t raw_accel_frd,
                                            ControlCommand_t cmd,
                                            float vbat_v,
                                            uint32_t cmd_age_ms,
                                            MotorOutput_t *out_motors) {
    return controller_step_dt(fc, raw_gyro_frd, raw_accel_frd, cmd, vbat_v, cmd_age_ms, CTRL_DT, out_motors);
}
