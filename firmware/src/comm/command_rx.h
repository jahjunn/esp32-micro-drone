#pragma once

#include "../flight/safety.h"

// 调用者在同一把锁中收帧、取样和复位。只保留最新杆量，上锁必须先被控制环读到。
typedef struct {
    ControlCommand_t command;
    uint32_t last_ms;
    uint8_t seq;
    bool valid;
    bool stop_pending;
} CommandRx_t;

static inline void command_rx_reset(CommandRx_t *rx) {
    rx->valid = false;
    rx->stop_pending = false;
    rx->command.armed = false;
    rx->command.throttle = 0.0f;
    safety_zero_attitude_targets(&rx->command);
}

static inline bool command_rx_push(CommandRx_t *rx, ControlCommand_t cmd,
                                   uint8_t seq, uint32_t now_ms) {
    if (rx->valid && now_ms - rx->last_ms > SAFETY_TIMEOUT_MS) {
        command_rx_reset(rx);
    }
    // 新连接、断流恢复先收上锁帧。不能让同一个控制拍内的 ARM 覆盖停机。
    if (cmd.armed && (!rx->valid || rx->stop_pending)) return false;
    if (rx->valid) {
        uint8_t delta = (uint8_t)(seq - rx->seq);
        if (delta == 0U || delta >= 128U) {
            // 旧帧不能续命或复位锁存。即便乱序也服从停机，按失联处理。
            if (!cmd.armed && rx->command.armed) command_rx_reset(rx);
            return false;
        }
    }
    rx->command = cmd;
    rx->last_ms = now_ms;
    rx->seq = seq;
    rx->valid = true;
    rx->stop_pending = !cmd.armed;
    return true;
}

static inline uint32_t command_rx_read(CommandRx_t *rx, ControlCommand_t *cmd, uint32_t now_ms) {
    uint32_t age = rx->valid ? now_ms - rx->last_ms : SAFETY_TIMEOUT_MS + 1U;
    if (age > SAFETY_TIMEOUT_MS) command_rx_reset(rx);
    // 仅读取包龄也要处理超时，但只有控制环实际取走指令才能确认停机。
    if (cmd) {
        *cmd = rx->command;
        rx->stop_pending = false;
    }
    return age;
}
