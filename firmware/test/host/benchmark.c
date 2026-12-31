// Host throughput only. Excludes I/O, timer wakeup, PWM and BLE.
#include <stdio.h>
#include <time.h>
#include "flight/controller.h"

enum { PERIOD = 1024, TICKS = 1024 * 1024, RUNS = 7 };
static Vector3_t gyro[PERIOD], gravity[PERIOD];
static ControlCommand_t commands[PERIOD / 8];

static int measure(const char *mode, bool armed, float throttle) {
    for (int i = 0; i < PERIOD; ++i) {
        float t = i * (2.0f * (float)M_PI / PERIOD);
        float roll = 0.10f * sinf(3 * t), pitch = 0.08f * cosf(2 * t);
        gyro[i] = (Vector3_t){0.74f * cosf(3 * t), -0.39f * sinf(2 * t), 0.12f * cosf(t)};
        gravity[i] = (Vector3_t){-sinf(pitch), sinf(roll) * cosf(pitch), cosf(roll) * cosf(pitch)};
        if (i % 8 == 0)
            commands[i / 8] = (ControlCommand_t){throttle, 0.12f * sinf(t), -0.09f * cosf(t), 0.1f, armed};
    }
    double times[RUNS];
    for (int run = -1; run < RUNS; ++run) {
        FlightController_t fc;
        MotorOutput_t m;
        controller_init(&fc);
        controller_set_gyro_bias(&fc, (Vector3_t){0});
        FlightState_t expected = armed ? FLIGHT_STATE_ARMED : FLIGHT_STATE_LOCKED;
        if (controller_step(&fc, gyro[0], gravity[0], (ControlCommand_t){.armed = armed}, 3.9f, 0, &m)
            != expected) return 1;
        double sum = 0.0;
        clock_t start = clock();
        for (int i = 0; i < TICKS; ++i) {
            int k = i % PERIOD;
            float dt = (i & 1) ? 0.0024f : 0.0026f;
            if (controller_step_dt(&fc, gyro[k], gravity[k], commands[k / 8],
                                   3.9f, (i % 8) * 5 / 2, dt, &m) != expected) return 1;
            sum += m.m1 + 2 * m.m2 + 3 * m.m3 + 4 * m.m4;
        }
        clock_t elapsed = clock() - start;
        if (elapsed <= 0 || !isfinite(sum) || (armed ? sum <= 0 : sum != 0)) return 1;
        if (armed && throttle == 0 && fabs(sum / TICKS - 10 * MOTOR_IDLE_DEFAULT) > 1e-6) return 1;
        if (run < 0) continue; // warmup
        double ns = (double)elapsed * 1e9 / CLOCKS_PER_SEC / TICKS;
        int j = run;
        while (j && times[j-1] > ns) {
            times[j] = times[j-1];
            --j;
        }
        times[j] = ns;
        if (run == RUNS - 1)
            printf("host %-6s median %.2f ns/tick [%.2f, %.2f], checksum %.9f\n",
                   mode, times[RUNS / 2], times[0], times[RUNS - 1], sum);
    }
    return 0;
}

int main(void) {
    printf("host controller_step_dt: %d x %d ticks/mode, FlightController_t=%u bytes\n",
           RUNS, TICKS, (unsigned)sizeof(FlightController_t));
    return measure("locked", false, 0) || measure("idle", true, 0) || measure("active", true, 0.55f);
}
