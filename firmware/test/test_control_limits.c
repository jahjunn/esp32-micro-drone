#include <stdio.h>
#include "../src/flight/controller.h"

#define CHECK(cond, msg) do { if (!(cond)) { \
    fprintf(stderr, "[FAIL] %s (line %d)\n", msg, __LINE__); return 1; \
} } while (0)

static const Vector3_t zero = {0}, level = {0, 0, 1};

static int start(FlightController_t *fc, MotorOutput_t *motors) {
    controller_init(fc);
    controller_set_gyro_bias(fc, zero);
    ControlCommand_t arm = {.armed = true};
    CHECK(controller_step(fc, zero, level, arm, 3.9f, 0, motors) == FLIGHT_STATE_ARMED,
          "level idle arm");
    return 0;
}

static int check_limits(void) {
    FlightController_t fc;
    MotorOutput_t m;
    for (int sign = -1; sign <= 1; sign += 2) {
        CHECK(start(&fc, &m) == 0, "initialize saturated flight");
        ControlCommand_t c = {1.0f, sign * 0.12f, -sign * 0.10f, sign * 0.35f, true};
        for (unsigned i = 0; i < 400; ++i) {
            CHECK(controller_step(&fc, zero, level, c, 3.9f, 0, &m) == FLIGHT_STATE_ARMED,
                  "sustained mixer saturation");
            CHECK(fmaxf(fmaxf(m.m1, m.m2), fmaxf(m.m3, m.m4)) > 0.99999f,
                  "at least one motor is at the upper rail");
        }
        printf("saturated sign=%d integral=(%.6f,%.6f,%.6f)\n", sign, fc.rate_roll_pid.integral,
               fc.rate_pitch_pid.integral, fc.rate_yaw_pid.integral);
        CHECK(fc.rate_roll_pid.integral == 0 && fc.rate_pitch_pid.integral == 0 &&
              fc.rate_yaw_pid.integral == 0, "mixer saturation cannot wind up unsaturated axes");
        fc.rate_roll_pid.integral = -sign * 0.01f;
        controller_step(&fc, zero, level, c, 3.9f, 0, &m);
        CHECK(fabsf(fc.rate_roll_pid.integral) < 0.01f, "unwinding stays enabled");
        c.throttle = 0.55f;
        for (unsigned i = 0; i < 20; ++i) controller_step(&fc, zero, level, c, 3.9f, 0, &m);
        CHECK(sign * fc.rate_roll_pid.integral > 0 && sign * fc.rate_pitch_pid.integral < 0 &&
              sign * fc.rate_yaw_pid.integral > 0, "integrators resume with headroom");
    }
    return 0;
}

int main(void) {
    CHECK(check_limits() == 0, "integral feedback");
    FlightController_t fc;
    MotorOutput_t m;
    ControlCommand_t c = {0.6f, 0.12f, 0.08f, 0.35f, true};
    for (unsigned phase = 1; phase < CTRL_OUTER_DIVIDER; ++phase) {
        for (int fault = 0; fault < 4; ++fault) {
            CHECK(start(&fc, &m) == 0, "initialize protection test");
            do {
                controller_step(&fc, zero, level, c, 3.9f, 0, &m);
            } while (fc.tick % CTRL_OUTER_DIVIDER != phase);
            CHECK(fc.desired_rate.x > 0 && fc.desired_rate.y > 0, "nonzero pilot target");
            if (fault == 0) fc.vbat_filtered = 3.29f;
            if (fault == 1) mahony_align_gravity(&fc.ahrs, (Vector3_t){0, 1, 0});
            if (fault == 2) mahony_align_gravity(&fc.ahrs, (Vector3_t){0, 0, -1});
            if (fault == 3) fc.ahrs.q0 = NAN;
            FlightState_t st = controller_step(&fc, zero, level, c, 3.2f, 0, &m);
            float average = (m.m1 + m.m2 + m.m3 + m.m4) * 0.25f;
            if (fault == 0) {
                CHECK(fabsf(average - 0.296f) < 1e-5f, "25 percent throttle yields 29.6 percent mean duty");
                CHECK(st == FLIGHT_STATE_LOWBAT_LAND && fc.desired_rate.x == 0 &&
                      fc.desired_rate.y == 0 && fc.desired_rate.z == 0, "land overrides cached targets");
            } else if (fault == 1) {
                CHECK(fabsf(average - 0.472f) < 1e-5f, "45 percent throttle yields 47.2 percent mean duty");
                CHECK(st == FLIGHT_STATE_ARMED && fc.safety.high_tilt_ticks == 1 &&
                      fc.desired_rate.x < 0 && fc.desired_rate.y == 0 && fc.desired_rate.z == 0,
                      "tilt recovery counters roll immediately");
            } else {
                CHECK(st == FLIGHT_STATE_FAILSAFE && m.m1 == 0 && m.m2 == 0 && m.m3 == 0 && m.m4 == 0,
                      "inverted or nonfinite quaternion stops on the same tick");
            }
        }
    }
    puts("[PASS] Mixer feedback and protection on every interleaved outer-loop phase");
    return 0;
}
