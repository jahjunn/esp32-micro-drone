#pragma once
#include <stdint.h>

// One simulated sensor per bus. Allow ACK with a wrong register readback.
struct TwoWire {
    uint8_t device_address = 0x68;
    uint8_t registers[256] = {};
    int corrupt_reg = -1;
    int cursor = 0;
    bool selecting = false;
    bool short_read = false;
    bool missing_byte = false;
    uint8_t address = 0;

    void beginTransmission(uint8_t addr) { selecting = true; address = addr; }
    void write(uint8_t value) {
        if (selecting) cursor = value;
        else registers[cursor++] = value;
        selecting = false;
    }
    int endTransmission(bool = true) { return address == device_address ? 0 : 1; }
    int requestFrom(int addr, int len) { return addr == address ? len - short_read : 0; }
    int read() {
        if (missing_byte) return -1;
        int index = cursor++;
        return registers[index] ^ (index == corrupt_reg ? 1 : 0);
    }
};
extern TwoWire Wire;
