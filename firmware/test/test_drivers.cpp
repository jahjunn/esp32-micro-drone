#include <stdio.h>
#include <string.h>
#include <math.h>
#include "../src/config.h"
#include "../src/drivers/motor_out.h"
#include "../src/drivers/mpu6050.h"
#include "../src/drivers/qmc5883p.h"
#include "../src/drivers/vbat.h"
#include "../src/flight/controller.h"

#define CHECK(cond, msg) do { if (!(cond)) { \
    fprintf(stderr, "[FAIL] %s (line %d)\n", msg, __LINE__); return 1; \
} } while (0)

TwoWire Wire;
static int fail_channel = -1;
static bool low[49], attached[49], invalid_setup;
static uint8_t pins[4];
static uint32_t duty[4];
void pinMode(uint8_t, int) {}
void digitalWrite(uint8_t pin, int value) { low[pin] = (value == LOW); }
uint32_t ledcSetup(uint8_t ch, uint32_t hz, uint8_t bits) {
    return (ch == fail_channel || hz != 20000 || bits != 10) ? 0 : hz;
}
void ledcAttachPin(uint8_t pin, uint8_t ch) {
    if (ch >= 4 || pin >= 49 || !low[pin] || duty[ch] != 0) { invalid_setup = true; return; }
    pins[ch] = pin;
    attached[pin] = true;
}
void ledcWrite(uint8_t ch, uint32_t value) {
    if (ch >= 4) { invalid_setup = true; return; }
    duty[ch] = value;
}
uint32_t analogReadMilliVolts(uint8_t pin) { return pin == 5 ? 1950 : 0; }

static int check_magnetometer() {
    TwoWire mag;
    mag.device_address = 0x2c;
    CHECK(!qmc5883p_init(mag) && mag.registers[0x0b] == 0, "reject wrong chip ID before resetting");
    mag.registers[0x00] = 0x80;
    CHECK(qmc5883p_init(mag), "QMC setup on its own bus");
    int16_t xyz[] = {11, 22, 33};
    mag.missing_byte = true;
    CHECK(!qmc5883p_read_raw(xyz, mag) && xyz[0] == 11 && xyz[1] == 22 && xyz[2] == 33,
          "QMC missing byte cannot become 0xff or change caller output");
    mag.missing_byte = false;
    mag.short_read = true;
    CHECK(!qmc5883p_read_raw(xyz, mag), "QMC short read");
    mag.short_read = false;
    auto data = mag.registers + 1;
    CHECK(!qmc5883p_read_raw(xyz, mag), "QMC all zero bus");
    memset(data, 0xff, 6);
    CHECK(!qmc5883p_read_raw(xyz, mag), "QMC all high bus");
    data[5] = 0x7f;
    CHECK(!qmc5883p_read_raw(xyz, mag) && xyz[0] == 11 && xyz[2] == 33,
          "QMC overrange on last axis leaves all caller values unchanged");
    const uint8_t sample[] = {0xa6, 0x0e, 0x5a, 0xf1, 0xff, 0x00};
    memcpy(data, sample, sizeof(sample));
    float field[3];
    TwoWire other = mag;
    CHECK(qmc5883p_chip_id(other) == 0x80 && !qmc5883p_read_gauss(field, other),
          "probing another bus cannot inherit or redirect the verified scale");
    CHECK(qmc5883p_read_gauss(field, mag) && field[0] == 1 && field[1] == -1 &&
          fabsf(field[2] - 255.0f / 3750.0f) < 1e-6f, "QMC signed little endian, single 0xff valid");
    mag.registers[0x09] = 3;
    CHECK(!qmc5883p_data_ready(mag), "QMC overflow overrides ready");
    mag.registers[0x09] = 1;
    CHECK(qmc5883p_data_ready(mag), "QMC healthy ready flag");
    float heading = -1;
    CHECK(qmc5883p_read_heading_deg(&heading, mag) && fabsf(heading - 45) < 1e-4f,
          "QMC heading from a known horizontal vector");
    qmc5883p_set_hard_iron(1, -1, 0);
    CHECK(!qmc5883p_read_heading_deg(&heading, mag), "zero horizontal projection has no heading");
    qmc5883p_set_hard_iron(0, 0, 0);
    CHECK(mag.registers[0x0a] == 0x09 && mag.registers[0x0b] == 0x08,
          "QMC 100 Hz normal mode, OSR8, 8 G");
    for (int reg = 0x0a; reg <= 0x0b; ++reg) {
        mag.corrupt_reg = reg;
        CHECK(!qmc5883p_init(mag), "QMC rejects incorrect config readback");
        CHECK(!qmc5883p_read_gauss(field, mag), "QMC failed configuration cannot reuse stale scale");
    }
    mag.corrupt_reg = -1;
    CHECK(qmc5883p_init(mag), "QMC reinitialization after fault");
    CHECK(qmc5883p_configure(QMC5883P_RANGE_2G, QMC5883P_ODR_50HZ, QMC5883P_OSR_4, mag) &&
          mag.registers[0x0a] == 0x15 && mag.registers[0x0b] == 0x0c &&
          qmc5883p_read_gauss(field, mag) && field[0] == 0.25f, "QMC verified range takes effect");
    return 0;
}

int main() {
    CHECK(check_magnetometer() == 0, "experimental magnetometer isolated from flight loop");
    const uint8_t v9[] = {1, 2, 6, 4};
    for (fail_channel = 0; fail_channel < 4; ++fail_channel) {
        memset(low, 0, sizeof(low));
        CHECK(!motor_out_init(), "timer setup failure reported");
        for (auto pin : v9) CHECK(low[pin] && !attached[pin], "all pins LOW, no partial attachment");
    }
    fail_channel = -1;
    CHECK(motor_out_init() && !invalid_setup && memcmp(pins, v9, 4) == 0, "v9 M1..4 PWM mapping");
    motor_out_write({0, 0.12f, 0.5f, 1});
    CHECK(duty[0] == 0 && duty[1] == 123 && duty[2] == 512 && duty[3] == 1023, "10-bit PWM");
    MotorDuty invalid = motor_out_prepare({0.6f, 1, NAN, 0.6f});
    CHECK(duty[1] == 123 && duty[2] == 512, "preparing PWM never touches hardware");
    motor_out_commit(invalid);
    for (auto d : duty) CHECK(d == 0, "one invalid channel inhibits all outputs");
    motor_out_write({1, 1, 1, 1});
    motor_out_stop_all();
    for (auto d : duty) CHECK(d == 0, "stop all PWM");
    vbat_init();
    CHECK(fabsf(vbat_read_volts() - 1.950f * VBAT_DIVIDER_RATIO) < 1e-5f,
          "GPIO5 1950 mV with configured divider");
    CHECK(PIN_I2C_SDA == 8 && PIN_I2C_SCL == 9 && I2C_CLOCK_HZ == 400000, "v9 I2C");
    CHECK(!mpu6050_init(Wire, MPU6050_I2C_ADDR), "unknown device rejected");
    Wire.registers[0x75] = 0x68;
    const int config_regs[] = {0x6B, 0x19, 0x1A, 0x1B, 0x1C};
    for (int reg : config_regs) {
        Wire.corrupt_reg = reg;
        CHECK(!mpu6050_init(Wire, MPU6050_I2C_ADDR), "wrong readback rejected");
    }
    Wire.corrupt_reg = -1;
    CHECK(mpu6050_init(Wire, MPU6050_I2C_ADDR), "valid MPU setup");
    Vector3_t g, a, gyro, gravity;
    auto raw = Wire.registers + 0x3B;
    CHECK(!mpu6050_read(&g, &a), "all zero bus");
    memset(raw, 0xff, 14);
    CHECK(!mpu6050_read(&g, &a), "all high bus");
    const uint8_t frame[] = {0x04,0, 0xfc,0, 0x10,0, 0,0, 0x06,0x68, 0xf9,0x98, 0x06,0x68};
    memcpy(raw, frame, sizeof(frame));
    Wire.short_read = true;
    CHECK(!mpu6050_read(&g, &a), "short burst");
    Wire.short_read = false;
    Wire.missing_byte = true;
    CHECK(!mpu6050_read(&g, &a), "missing data byte");
    Wire.missing_byte = false;
    CHECK(mpu6050_read(&g, &a), "valid burst");
    controller_map_flu_to_frd(g, a, &gyro, &gravity);
    const float rate = 100.0f * (float)M_PI / 180.0f;
#if defined(MPU6050_MOUNT_CW_DEG) && MPU6050_MOUNT_CW_DEG == 0
    CHECK(gravity.x == -0.25f && gravity.y == -0.25f && gravity.z == 1, "forward mount gravity");
    CHECK(fabsf(gyro.x - rate) < 1e-5f && fabsf(gyro.y - rate) < 1e-5f &&
          fabsf(gyro.z + rate) < 1e-5f, "forward mount angular rate");
#else
    CHECK(gravity.x == 0.25f && gravity.y == -0.25f && gravity.z == 1, "P1 right mount gravity");
    CHECK(fabsf(gyro.x + rate) < 1e-5f && fabsf(gyro.y - rate) < 1e-5f &&
          fabsf(gyro.z + rate) < 1e-5f, "P1 right mount angular rate");
#endif
    // Feed isolated physical tilts through the register bus, calibration, AHRS and PWM.
    // Each row corresponds to right wing down, then nose up. No angular motion.
#if MPU6050_MOUNT_CW_DEG == 90
    const int16_t tilts[][2] = {{-1024, 0}, {0, 1024}};
#else
    const int16_t tilts[][2] = {{0, 1024}, {1024, 0}};
#endif
    for (int axis = 0; axis < 2; ++axis) {
        memset(raw, 0, 14);
        raw[0] = (uint8_t)(tilts[axis][0] / 256);
        raw[2] = (uint8_t)(tilts[axis][1] / 256);
        raw[4] = 0x0f;
        raw[5] = 0x7e;
        CHECK(mpu6050_read(&g, &a), "read static tilt");
        controller_map_flu_to_frd(g, a, &gyro, &gravity);
        FlightController_t fc;
        controller_init(&fc);
        MotorOutput_t motors;
        ControlCommand_t cmd = {};
        for (unsigned i = 0; i < CTRL_GYRO_CAL_SAMPLES; ++i) {
            CHECK(controller_step(&fc, gyro, gravity, cmd, 3.9f, 0, &motors) == FLIGHT_STATE_LOCKED,
                  "no arm during calibration");
        }
        cmd.armed = true;
        CHECK(controller_step(&fc, gyro, gravity, cmd, 3.9f, 0, &motors) == FLIGHT_STATE_ARMED,
              "idle arm after calibration");
        cmd.throttle = 0.5f;
        controller_step(&fc, gyro, gravity, cmd, 3.9f, 0, &motors);
        motor_out_write(motors);
        if (axis == 0) {
            CHECK(fc.attitude.roll > 0 && fabsf(fc.attitude.pitch) < 1e-5f &&
                  duty[0] == duty[1] && duty[2] == duty[3] && duty[0] > duty[2],
                  "right wing down corrects only roll");
        } else {
            CHECK(fc.attitude.pitch > 0 && fabsf(fc.attitude.roll) < 1e-5f &&
                  duty[1] == duty[2] && duty[0] == duty[3] && duty[1] > duty[0],
                  "nose up corrects only pitch");
        }
    }
    printf("[PASS] v9 PWM, ADC, QMC and MPU faults, tilt correction (mount %d deg)\n", MPU6050_MOUNT_CW_DEG);
    return 0;
}
