// Text hex transport keeps the exact BLE bytes intact on both Windows and Linux.
#include <stdio.h>
#include "../../src/comm/command_rx.h"
#include "../../src/comm/protocol.h"
#include "../../src/flight/controller.h"

int main(void) {
    FlightController_t fc;
    CommandRx_t rx = {0};
    MotorOutput_t motors;
    Vector3_t zero = {0}, level = {0, 0, 1};
    controller_init(&fc);
    for (unsigned i = 0; i < CTRL_GYRO_CAL_SAMPLES; ++i)
        controller_step(&fc, zero, level, (ControlCommand_t){0}, 3.95f, 0, &motors);

    uint32_t now = 0;
    unsigned mv;
    while (scanf("%u", &mv) == 1) {
        uint8_t bytes[PROTOCOL_CTRL_FRAME_SIZE], seq;
        for (unsigned i = 0; i < sizeof(bytes); ++i) {
            unsigned byte;
            if (scanf("%2x", &byte) != 1) return 1;
            bytes[i] = (uint8_t)byte;
        }
        ControlCommand_t cmd;
        if (protocol_parse_control(bytes, sizeof(bytes), &cmd, &seq) != PROTOCOL_OK ||
            !command_rx_push(&rx, cmd, seq, now)) return 1;
        for (unsigned tick = 0; tick < 8; ++tick) {
            uint32_t age = command_rx_read(&rx, &cmd, now + tick * 5 / 2);
            controller_step(&fc, zero, level, cmd, mv * 0.001f, age, &motors);
        }
        BleTelemetryPacket_t packet;
        EulerAngle_t attitude;
        mahony_to_euler(&fc.ahrs, &attitude);
        protocol_pack_telemetry(seq, fc.safety.state, fc.vbat_filtered, attitude, motors, 0, &packet);
        for (unsigned i = 0; i < sizeof(packet); ++i) printf("%02x", ((const uint8_t *)&packet)[i]);
        puts("");
        now += 20;
    }
    return ferror(stdin) || ferror(stdout) || !now;
}
