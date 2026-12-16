#include <stdio.h>
#include "../src/flight/loop_timing.h"

#define CHECK(cond, msg) do { if (!(cond)) { puts("[FAIL] " msg); return 1; } } while (0)

int main(void) {
    LoopTiming_t window = {0};
    uint16_t ble_us = loop_timing_record(&window, -1, 620, 1);
    CHECK(window.samples == 1 && window.max_period_us == 0 && window.last_period_us == 0,
          "startup has no previous wake");
    CHECK(ble_us == 620 && window.max_exec_us == 620, "startup execution time is retained");
    loop_timing_stages(&window, 45, 460, 85, 30, true, 2500);
    loop_timing_stages(&window, 35, 5200, 65, 31, false, 7240);
    CHECK(window.imu_errors == 1 && window.max_imu_us == 5200 && window.max_adc_us == 45 &&
          window.max_control_us == 85 && window.max_output_us == 31, "independent stage maxima");
    loop_timing_stages(&window, 45, 460, 85, 30, true, 1250);
    loop_timing_stages(&window, 45, 460, 85, 30, true, 3750);
    loop_timing_stages(&window, 45, 460, 85, 30, true, 1249);
    CHECK(window.dt_clamps == 2, "both short and long intervals counted outside inclusive clamp");

    loop_timing_record(&window, 7500, 600, 3);
    loop_timing_record(&window, 2500, 500, 1);
    CHECK(window.last_period_us == 2500 && window.max_period_us == 7500 && window.max_exec_us == 620,
          "a delayed wake with short execution remains visible");
    CHECK(window.backlog_ticks == 2 && window.wait_timeouts == 0, "three notifications coalesce two ticks");

    ble_us = loop_timing_record(&window, 10000, 70000, 0);
    CHECK(window.wait_timeouts == 1 && window.backlog_ticks == 2 && window.samples == 4,
          "timeout is counted separately from coalesced notifications");
    CHECK(window.max_exec_us == 70000 && ble_us == UINT16_MAX && window.overruns == 1,
          "long execution cannot wrap BLE time");
    loop_timing_record(&window, 2500, CTRL_LOOP_PERIOD_US - 1, 1);
    loop_timing_record(&window, 2500, CTRL_LOOP_PERIOD_US, 1);
    CHECK(window.overruns == 2, "full period execution uses up the deadline");

    window = (LoopTiming_t){0};
    loop_timing_record(&window, 2501, 410, 1);
    CHECK(window.samples == 1 && window.max_period_us == 2501 && window.max_exec_us == 410 &&
          window.backlog_ticks == 0 && window.wait_timeouts == 0 &&
          window.imu_errors == 0 && window.overruns == 0 && window.max_imu_us == 0,
          "new window accepts cross-window interval");
    CHECK(timing_us(UINT64_C(0x100000001)) == UINT32_MAX, "long duration saturates");
    puts("[PASS] Control loop timing");
    return 0;
}
