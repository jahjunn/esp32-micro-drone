// Text hex transport keeps the exact BLE bytes intact on both Windows and Linux.
#ifdef HOST_PACED
#include "pace.h"
#else
static inline void pace_init(void) {}
static inline void pace_begin(void) {}
static inline void pace_end(void) {}
static inline void pace_report(void) {}
#endif
#include <stdio.h>
#include <string.h>
#include "../../src/comm/command_rx.h"
#include "../../src/comm/protocol.h"
#include "../../src/flight/controller.h"

int main(int argc, char **argv) {
    if (argc == 2 && strcmp(argv[1], "--limits") == 0) {
        // Read the compiled values, including expressions and float rounding.
#define LIMIT(name) printf(#name " %.9g\n", (double)(name))
        LIMIT(SAFETY_ARM_MAX_THROTTLE);
        LIMIT(SAFETY_VBAT_WARN_V);
        LIMIT(SAFETY_VBAT_LAND_V);
        LIMIT(CTRL_VBAT_MAX_V);
        LIMIT(CTRL_VBAT_LPF_ALPHA);
        LIMIT(CTRL_AUTH_FULL_THROTTLE);
        LIMIT(MOTOR_IDLE_DEFAULT);
        LIMIT(SAFETY_MAX_TILT_RAD);
        LIMIT(SAFETY_TILT_RECOVER_OK_RAD);
        LIMIT(SAFETY_EXTREME_TILT_RAD);
        LIMIT(SAFETY_TILT_RECOVER_MAX_THROTTLE);
        LIMIT(SAFETY_LAND_MAX_THROTTLE);
        LIMIT(SAFETY_TIMEOUT_MS);
        LIMIT(SAFETY_TILT_GRACE_TICKS);
        LIMIT(CTRL_LOOP_HZ);
        LIMIT(PROTOCOL_MAX_TILT_DEG);
        LIMIT(PROTOCOL_MAX_YAW_RATE_DPS);
#undef LIMIT
        return ferror(stdout) ? 1 : 0;
    }
    if (argc == 2 && strcmp(argv[1], "--ble-ids") == 0) {
        printf("%s %s %s %s\n", UAV_BLE_DEVICE_NAME, UAV_BLE_SERVICE_UUID,
               UAV_BLE_CHAR_CTRL_UUID, UAV_BLE_CHAR_TELEM_UUID);
        return 0;
    }
    // Optional per-command mask, bit 0 is the earliest IMU tick of the interval.
    bool inject_gaps = argc == 2 && strcmp(argv[1], "--imu-gaps") == 0;
    if (argc != 1 && !inject_gaps) return 1;
    FlightController_t fc;
    CommandRx_t rx = {0};
    MotorOutput_t motors;
    Vector3_t zero = {0}, level = {0, 0, 1};
    controller_init(&fc);
    pace_init();
    for (unsigned i = 0; i < CTRL_GYRO_CAL_SAMPLES; ++i) {
        pace_begin();
        controller_step(&fc, zero, level, (ControlCommand_t){0}, 3.95f, 0, &motors);
        pace_end();
    }
    if (!fc.gyro_calibrated) return 1;

    uint32_t now = 0;
    unsigned mv;
    while (scanf("%u", &mv) == 1) {
        unsigned gaps = 0;
        if (inject_gaps && (scanf("%u", &gaps) != 1 || gaps > 255)) return 1;
        ControlCommand_t cmd;
        uint8_t seq;
        char first;
        if (scanf(" %c", &first) != 1) return 1;
        if (first == '-') {
            // A missing control packet. Keep sampling, label the telemetry for this interval.
            unsigned index;
            if (scanf("%u", &index) != 1 || index > 255) return 1;
            seq = (uint8_t)index;
        } else {
            if (ungetc(first, stdin) == EOF) return 1;
            uint8_t bytes[PROTOCOL_CTRL_FRAME_SIZE];
            for (unsigned i = 0; i < sizeof(bytes); ++i) {
                unsigned byte;
                if (scanf("%2x", &byte) != 1) return 1;
                bytes[i] = (uint8_t)byte;
            }
            if (protocol_parse_control(bytes, sizeof(bytes), &cmd, &seq) != PROTOCOL_OK ||
                !command_rx_push(&rx, cmd, seq, now)) return 1;
        }
        for (unsigned tick = 0; tick < 8; ++tick) {
            pace_begin();
            uint32_t age = command_rx_read(&rx, &cmd, now + tick * 5 / 2);
            Vector3_t missing = {NAN, NAN, NAN};
            bool lost = (gaps & (1U << tick)) != 0;
            controller_step(&fc, lost ? missing : zero, lost ? missing : level,
                            cmd, mv * 0.001f, age, &motors);
            pace_end();
        }
        BleTelemetryPacket_t packet;
        EulerAngle_t attitude;
        mahony_to_euler(&fc.ahrs, &attitude);
        protocol_pack_telemetry(seq, fc.safety.state, fc.vbat_filtered, attitude, motors, 0, &packet);
        for (unsigned i = 0; i < sizeof(packet); ++i) printf("%02x", ((const uint8_t *)&packet)[i]);
        puts("");
        now += 20;
    }
    pace_report();
    return ferror(stdin) || ferror(stdout) || !now;
}
