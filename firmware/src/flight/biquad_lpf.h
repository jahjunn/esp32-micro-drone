/*
    物理痛点：
    我们的8520空心杯电机高速运转时，转速很大，机架会产生高频抖动。
    原始传感器数据直接进入控制器，可能放大这种抖动，增加电机和 MOS 管的负担。

    解决思路：
    为了让传感器数据更平滑，降低高频抖动的影响，我们可以在传感器数据输入到控制算法之前，先对其进行低通滤波处理。
    用低通滤波器衰减剧烈跳动的高频振动，保留低频姿态变化。

    每秒读取400次传感器数据。加速度计用40 Hz截止频率，陀螺仪用80 Hz。
    二阶低通滤波器在截止频率附近逐渐衰减，较高频率的振动仍可能有残留。
*/

#pragma once

#include <math.h>

// 如果标准库没有定义圆周率 M_PI，我们手动补上
#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif

// 1. 定义二阶低通滤波器的“状态盒子”：
// 作用：保存滤波系数（决定筛子孔径大小）和前两拍的历史数据（输入/输出保持同量纲，如 [rad/s] 或 [g]）
// 相同采样率、截止频率的轴共用系数，各自保留输入和输出历史。
typedef struct {
    // 5 个滤波器系数（由采样频率和截止频率共同决定），其中两个相等。
    float b0, b1, a1, a2; // 对称分子 b2 = b0
} BiquadCoeffs_t;

typedef struct {
    // 4 个历史记忆槽：用来存前两拍的输入(x)和输出(y)
    float x1; // 上一拍的原始输入 x[n-1]
    float x2; // 上两拍的原始输入 x[n-2]
    float y1; // 上一拍的滤波输出 y[n-1]
    float y2; // 上两拍的滤波输出 y[n-2]
} BiquadState_t;

// 2. 滤波器初始化函数（开机时调用一次）：
// 输入：sample_freq 采样频率 [Hz]（如 400Hz），cutoff_freq 截止频率 [Hz]（如 40Hz / 80Hz）
static inline BiquadCoeffs_t biquad_coeffs(float sample_freq, float cutoff_freq) {
    // 利用双线性变换公式，计算二阶巴特沃斯（Butterworth）系数
    // 其中 Q = 1 / sqrt(2) ≈ 0.70710678f，保证通带最平坦、不产生额外谐振尖峰
    float omega = 2.0f * (float)M_PI * cutoff_freq / sample_freq;
    float sn    = sinf(omega);
    float cs    = cosf(omega);
    float alpha = sn / (2.0f * 0.70710678f); // Q = 0.7071 (巴特沃斯特性)

    float a0 = 1.0f + alpha;

    // 归一化后的 5 个核心系数，更新时 b2 直接复用 b0。
    BiquadCoeffs_t c = {((1.0f - cs) * 0.5f) / a0, (1.0f - cs) / a0,
                        (-2.0f * cs) / a0, (1.0f - alpha) / a0};
    return c;
}

// 3. 滤波器核心计算函数（每次循环 400Hz 调用一次）：
// 输入：当前传感器带噪原始值 input [rad/s] 或 [g]
// 输出：滤除高频震动后的平滑值 output（与 input 同单位）
static inline float biquad_step(const BiquadCoeffs_t *c, BiquadState_t *s, float input) {
    // 【步骤 1：套用二阶差分方程算出当前输出】
    // 保持逐项求和顺序，避免改动浮点舍入。
    float output = c->b0 * input + c->b1 * s->x1 + c->b0 * s->x2
                 - c->a1 * s->y1 - c->a2 * s->y2;
    // 【步骤 2：滚动更新记忆槽（为下一拍做准备）】
    s->x2 = s->x1;
    s->x1 = input;
    s->y2 = s->y1;
    s->y1 = output;
    return output;
}

// 4. 将滤波器历史状态直接预充电到指定稳态值 steady_val [与 input 同单位]（消除开机首拍从 0 爬升的冷启动延迟）
static inline void biquad_reset_state(BiquadState_t *s, float steady_val) {
    s->x1 = s->x2 = s->y1 = s->y2 = steady_val;
}

// 单轴调用仍可由一个对象持有系数和历史。
typedef struct {
    BiquadCoeffs_t coeff;
    BiquadState_t state;
} BiquadLPF_t;

// 保留单轴 biquad_reset_to(&lpf, value) 接口，飞控也可直接预充某一轴的历史。
static inline void biquad_reset_to(BiquadLPF_t *lpf, float value) {
    biquad_reset_state(&lpf->state, value);
}
#ifdef __cplusplus
static inline void biquad_reset_to(BiquadState_t *s, float value) {
    biquad_reset_state(s, value);
}
#else
#define biquad_reset_to(p, v) _Generic((p), BiquadState_t*: biquad_reset_state, \
                                             BiquadLPF_t*: biquad_reset_to)((p), (v))
#endif

static inline void biquad_init(BiquadLPF_t *lpf, float sample_freq, float cutoff_freq) {
    lpf->coeff = biquad_coeffs(sample_freq, cutoff_freq);
    // 开机时清空历史记忆槽
    biquad_reset_to(lpf, 0.0f);
}

static inline float biquad_update(BiquadLPF_t *lpf, float input) {
    return biquad_step(&lpf->coeff, &lpf->state, input);
}
