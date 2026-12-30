#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "../config.h"
#include "voltage.h"

// One serial reporting window. Durations use the raw clock, before flight dt clamping.
typedef struct {
    uint32_t samples;
    uint32_t last_period_us;
    uint32_t max_period_us;
    uint32_t max_exec_us;
    uint32_t backlog_ticks;
    uint32_t wait_timeouts;
    uint32_t overruns;
    uint32_t imu_errors;
    uint32_t cal_accel_restarts;
    uint32_t dt_clamps;
    uint32_t max_adc_us;
    uint32_t max_imu_us;
    uint32_t max_control_us;
    uint32_t max_output_us;
    VbatCounts_t vbat;
} LoopTiming_t;

static inline uint32_t timing_us(uint64_t elapsed_us) {
    return elapsed_us > UINT32_MAX ? UINT32_MAX : (uint32_t)elapsed_us;
}

// Return the same execution time saturated to the 16-bit BLE telemetry field.
static inline uint16_t loop_timing_record(LoopTiming_t *window, int64_t period_us,
                                          uint32_t exec_us, uint32_t notifications) {
    window->samples++;
    // The first iteration has an execution time but no preceding wake-up.
    if (period_us >= 0) {
        window->last_period_us = timing_us((uint64_t)period_us);
        if (window->last_period_us > window->max_period_us) {
            window->max_period_us = window->last_period_us;
        }
    }
    if (exec_us > window->max_exec_us) {
        window->max_exec_us = exec_us;
    }
    if (exec_us >= CTRL_LOOP_PERIOD_US) window->overruns++;
    if (notifications == 0U) {
        window->wait_timeouts++;
    } else {
        // ulTaskNotifyTake(pdTRUE, ...) consumes the entire batch in one iteration.
        window->backlog_ticks += notifications - 1U;
    }
    return (uint16_t)(exec_us > UINT16_MAX ? UINT16_MAX : exec_us);
}

// Each peak can belong to a different tick. Do not add peaks to estimate total time.
static inline void loop_timing_stages(LoopTiming_t *window, uint32_t adc, uint32_t imu,
                                      uint32_t control, uint32_t output, bool imu_ok,
                                      uint32_t sample_interval_us) {
    if (!imu_ok) window->imu_errors++;
    if (sample_interval_us < CTRL_LOOP_PERIOD_US / 2U ||
        sample_interval_us > CTRL_LOOP_PERIOD_US * 3U / 2U) window->dt_clamps++;
    if (adc > window->max_adc_us) window->max_adc_us = adc;
    if (imu > window->max_imu_us) window->max_imu_us = imu;
    if (control > window->max_control_us) window->max_control_us = control;
    if (output > window->max_output_us) window->max_output_us = output;
}
