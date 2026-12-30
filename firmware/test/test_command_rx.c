#include <stdio.h>
#include "../src/comm/command_rx.h"
#include "../src/comm/protocol.h"

#define CHECK(cond, msg) do { if (!(cond)) { \
    fprintf(stderr, "[FAIL] %s (line %d)\n", msg, __LINE__); return 1; \
} } while (0)

int main(void) {
    CommandRx_t rx = {0};
    ControlCommand_t arm = {0, 0, 0, 0, true}, stop = {0}, cmd;
    uint32_t start = UINT32_MAX - 19U;
    CHECK(!command_rx_push(&rx, arm, 253, start), "first command must be disarm");
    CHECK(command_rx_push(&rx, stop, 254, start), "first disarm");
    CHECK(command_rx_read(&rx, &cmd, start) == 0 && !cmd.armed, "disarm consumed");
    CHECK(command_rx_push(&rx, arm, 255, start + 10U), "arm after disarm");
    arm.throttle = 0.55f;
    CHECK(command_rx_push(&rx, arm, 0, 0), "sequence and millis rollover");
    CHECK(!command_rx_push(&rx, arm, 255, 200), "old frame ignored");
    CHECK(!command_rx_push(&rx, arm, 0, 499), "duplicate cannot refresh timer");
    CHECK(command_rx_read(&rx, &cmd, 500) == 500 && cmd.throttle == arm.throttle, "timeout boundary");
    CHECK(!command_rx_push(&rx, arm, 1, 501), "gap between reads cannot hide timeout");
    CHECK(command_rx_read(&rx, &cmd, 501) > SAFETY_TIMEOUT_MS && !cmd.armed && cmd.throttle == 0,
          "timed out stream cannot acknowledge a fault");
    CHECK(command_rx_push(&rx, stop, 87, 520), "resync after timeout");
    command_rx_read(&rx, &cmd, 521);
    arm.throttle = 0;
    CHECK(command_rx_push(&rx, arm, 88, 540), "arm after resync");
    BleControlPacket_t pkt;
    protocol_pack_control(&arm, 89, PROTOCOL_FLAG_KILL, &pkt);
    uint8_t seq;
    CHECK(protocol_parse_control((const uint8_t *)&pkt, sizeof(pkt), &cmd, &seq) == PROTOCOL_OK &&
          !cmd.armed && command_rx_push(&rx, cmd, seq, 560), "KILL overrides ARM");
    CHECK(command_rx_read(&rx, NULL, 561) == 1 && rx.stop_pending,
          "an age query cannot consume pending KILL");
    CHECK(!command_rx_push(&rx, arm, 90, 561), "pending KILL cannot be overwritten");
    CHECK(command_rx_read(&rx, &cmd, 562) == 2 && !cmd.armed, "KILL reaches control task");
    CHECK(command_rx_push(&rx, arm, 91, 580), "new arm after stop was consumed");
    CHECK(!command_rx_push(&rx, stop, 90, 581) &&
          command_rx_read(&rx, &cmd, 582) > SAFETY_TIMEOUT_MS && !cmd.armed,
          "out-of-order stop cuts thrust without clearing failsafe");
    command_rx_reset(&rx);
    CHECK(!command_rx_push(&rx, arm, 0, 600), "reconnection requires disarm");
    CHECK(command_rx_push(&rx, stop, 1, 601), "resync before age-only timeout");
    CHECK(command_rx_read(&rx, NULL, 1101) == 500 && rx.valid && rx.stop_pending,
          "age-only timeout boundary preserves disarm");
    CHECK(command_rx_read(&rx, NULL, 1102) == 501 && !rx.valid && !rx.stop_pending,
          "age-only timeout invalidates expired commands");
    puts("[PASS] BLE command order, stop priority, timeout and rollover");
    return 0;
}
