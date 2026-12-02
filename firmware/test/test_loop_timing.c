#include <stdio.h>
#include "../src/flight/loop_timing.h"

#define CHECK(cond, msg) do { if (!(cond)) { puts("[FAIL] " msg); return 1; } } while (0)

int main(void) {
    LoopTiming_t window = {0};
    uint16_t ble_us = loop_timing_record(&window, -1, 620, 1);
    CHECK(window.samples == 1 && window.max_period_us == 0 && window.last_period_us == 0,
          "startup has no previous wake");
    CHECK(ble_us == 620 && window.max_exec_us == 620, "startup execution time is retained");

    loop_timing_record(&window, 7500, 600, 3);
    loop_timing_record(&window, 2500, 500, 1);
    CHECK(window.last_period_us == 2500 && window.max_period_us == 7500 && window.max_exec_us == 620,
          "a delayed wake with short execution remains visible");
    CHECK(window.backlog_ticks == 2 && window.wait_timeouts == 0, "three notifications coalesce two ticks");

    ble_us = loop_timing_record(&window, 10000, 70000, 0);
    CHECK(window.wait_timeouts == 1 && window.backlog_ticks == 2 && window.samples == 4,
          "timeout is counted separately from coalesced notifications");
    CHECK(window.max_exec_us == 70000 && ble_us == UINT16_MAX, "long execution cannot wrap BLE time");

    window = (LoopTiming_t){0};
    loop_timing_record(&window, 2501, 410, 1);
    CHECK(window.samples == 1 && window.max_period_us == 2501 && window.max_exec_us == 410 &&
          window.backlog_ticks == 0 && window.wait_timeouts == 0, "new window accepts cross-window interval");
    CHECK(timing_us(UINT64_C(0x100000001)) == UINT32_MAX, "long duration saturates");
    puts("[PASS] Control loop timing");
    return 0;
}
