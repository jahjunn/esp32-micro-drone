#pragma once

#include <stdint.h>

// One serial reporting window. Durations use the raw clock, before flight dt clamping.
typedef struct {
    uint32_t samples;
    uint32_t last_period_us;
    uint32_t max_period_us;
    uint32_t max_exec_us;
    uint32_t backlog_ticks;
    uint32_t wait_timeouts;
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
    if (notifications == 0U) {
        window->wait_timeouts++;
    } else {
        // ulTaskNotifyTake(pdTRUE, ...) consumes the entire batch in one iteration.
        window->backlog_ticks += notifications - 1U;
    }
    return (uint16_t)(exec_us > UINT16_MAX ? UINT16_MAX : exec_us);
}
