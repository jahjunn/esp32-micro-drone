#include "qmc5883p.h"

#include <math.h>

// ============================================================
// QMC5883P 驱动实现
//   寄存器映射与 QMC5883L 不同，切勿混用。
//   寄存器与工作模式按 QST QMC5883P Rev E §6、§9 核对。
// ============================================================

// 公共 API 只保留一套量程与硬铁校准。探测其他总线不能改变已验证的量程归属。
static const TwoWire *s_configured_bus = nullptr;
static float    s_hard_iron[3] = {0.0f, 0.0f, 0.0f};
static float    s_lsb_per_g = 3750.0f;   // 默认 ±8G

static bool reg_write(TwoWire &wire, uint8_t reg, uint8_t val) {
    wire.beginTransmission(QMC5883P_ADDR);
    wire.write(reg);
    wire.write(val);
    return wire.endTransmission() == 0;
}

static bool reg_read(TwoWire &wire, uint8_t reg, uint8_t *buf, uint8_t len) {
    wire.beginTransmission(QMC5883P_ADDR);
    wire.write(reg);
    if (wire.endTransmission(false) != 0) {
        return false;
    }
    if (wire.requestFrom((int)QMC5883P_ADDR, (int)len) != len) {
        return false;
    }
    for (uint8_t i = 0; i < len; i++) {
        int value = wire.read();
        if (value < 0) return false;
        buf[i] = (uint8_t)value;
    }
    return true;
}

float qmc5883p_lsb_per_gauss(void) {
    return s_lsb_per_g;
}

void qmc5883p_set_hard_iron(float ox, float oy, float oz) {
    if (!isfinite(ox) || !isfinite(oy) || !isfinite(oz)) return;
    s_hard_iron[0] = ox;
    s_hard_iron[1] = oy;
    s_hard_iron[2] = oz;
}

uint8_t qmc5883p_chip_id(TwoWire &wire) {
    uint8_t id = 0;
    if (!reg_read(wire, QMC5883P_REG_CHIPID, &id, 1)) {
        return 0;
    }
    return id;
}

bool qmc5883p_configure(qmc5883p_range_t range,
                        qmc5883p_odr_t odr,
                        qmc5883p_osr_t osr,
                        TwoWire &wire) {
    if (s_configured_bus == &wire) s_configured_bus = nullptr;
    if ((unsigned)range > 3 || (unsigned)odr > 3 || (unsigned)osr > 3) return false;
    // 只有 Normal 按 ODR 定时采样，Continuous 会以最高速率运行。
    uint8_t c1 = (uint8_t)(((uint8_t)osr << 4) |
                           ((uint8_t)odr << 2) |
                           (uint8_t)QMC5883P_MODE_NORMAL);

    // CONTROL2：不复位/不自检 | 量程 | Set-Reset ON(00)
    uint8_t c2 = (uint8_t)(((uint8_t)range << 2) | 0x00);

    uint8_t actual = 0;
    if (!reg_write(wire, QMC5883P_REG_CONTROL1, QMC5883P_MODE_SUSPEND) ||
        !reg_write(wire, QMC5883P_REG_CONTROL2, c2) ||
        !reg_read(wire, QMC5883P_REG_CONTROL2, &actual, 1) || (actual & 0xcfU) != c2 ||
        !reg_write(wire, QMC5883P_REG_CONTROL1, c1) ||
        !reg_read(wire, QMC5883P_REG_CONTROL1, &actual, 1) || actual != c1) return false;

    switch (range) {
        case QMC5883P_RANGE_30G: s_lsb_per_g = 1000.0f;  break;
        case QMC5883P_RANGE_12G: s_lsb_per_g = 2500.0f;  break;
        case QMC5883P_RANGE_8G:  s_lsb_per_g = 3750.0f;  break;
        case QMC5883P_RANGE_2G:  s_lsb_per_g = 15000.0f; break;
        default: return false;
    }

    s_configured_bus = &wire;
    return true;
}

bool qmc5883p_init(TwoWire &wire) {
    if (s_configured_bus == &wire) s_configured_bus = nullptr;
    if (qmc5883p_chip_id(wire) != QMC5883P_CHIP_ID ||
        !reg_write(wire, QMC5883P_REG_CONTROL2, 0x80)) {
        return false;
    }
    delay(50);

    return qmc5883p_chip_id(wire) == QMC5883P_CHIP_ID &&
           qmc5883p_configure(QMC5883P_RANGE_8G, QMC5883P_ODR_100HZ, QMC5883P_OSR_8, wire);
}

bool qmc5883p_data_ready(TwoWire &wire) {
    uint8_t st = 0;
    if (!reg_read(wire, QMC5883P_REG_STATUS, &st, 1)) {
        return false;
    }
    return (st & (QMC5883P_STATUS_DRDY | QMC5883P_STATUS_OVFL)) == QMC5883P_STATUS_DRDY;
}

bool qmc5883p_read_raw(int16_t out[3], TwoWire &wire) {
    if (!out) return false;
    uint8_t buf[6] = {0};
    // 从 XOUT_LSB(0x01) 连续读 6 字节：X/Y/Z 各 16 位，小端
    if (!reg_read(wire, QMC5883P_REG_XOUT_LSB, buf, 6)) {
        return false;
    }

    int16_t xyz[3];
    for (int i = 0; i < 3; ++i) {
        xyz[i] = (int16_t)(((uint16_t)buf[2*i + 1] << 8) | buf[2*i]);
        if (xyz[i] < -30000 || xyz[i] > 30000) return false;
    }
    if (xyz[0] == xyz[1] && xyz[1] == xyz[2] && (xyz[0] == 0 || xyz[0] == -1)) return false;
    for (int i = 0; i < 3; ++i) out[i] = xyz[i];
    return true;
}

bool qmc5883p_read_gauss(float out[3], TwoWire &wire) {
    int16_t raw[3];
    if (!out || s_configured_bus != &wire || !qmc5883p_read_raw(raw, wire)) {
        return false;
    }

    out[0] = (float)raw[0] / s_lsb_per_g - s_hard_iron[0];
    out[1] = (float)raw[1] / s_lsb_per_g - s_hard_iron[1];
    out[2] = (float)raw[2] / s_lsb_per_g - s_hard_iron[2];
    return true;
}

bool qmc5883p_read_heading_deg(float *heading_deg, TwoWire &wire) {
    float g[3];
    if (!heading_deg || !qmc5883p_read_gauss(g, wire) || (g[0] == 0 && g[1] == 0)) {
        return false;
    }

    // 水平放置时用 X/Y 计算航向；机头方向按实际安装调整符号
    float heading = atan2f(-g[1], g[0]) * 57.29577951308232f;
    if (heading < 0.0f) {
        heading += 360.0f;
    }
    *heading_deg = heading;
    return true;
}
