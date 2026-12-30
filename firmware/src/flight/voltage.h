#pragma once

#include <math.h>
#include <stdint.h>

#define CTRL_VBAT_MAX_V 4.50f  // 1S 采样合理性上界，非充电或工作电压

// 分类描述 ADC 换算值，不推断过充、断线或电池实际电压。
typedef enum {
    VBAT_SAMPLE_OK, VBAT_SAMPLE_NONPOSITIVE, VBAT_SAMPLE_HIGH, VBAT_SAMPLE_NONFINITE
} VbatSample_t;

static inline VbatSample_t vbat_classify(float volts) {
    if (!isfinite(volts)) return VBAT_SAMPLE_NONFINITE;
    if (volts <= 0.0f) return VBAT_SAMPLE_NONPOSITIVE;
    if (volts > CTRL_VBAT_MAX_V) return VBAT_SAMPLE_HIGH;
    return VBAT_SAMPLE_OK;
}

typedef struct {
    uint32_t nonpositive;
    uint32_t high;
    uint32_t nonfinite;
} VbatCounts_t;

static inline void vbat_record(VbatCounts_t *counts, VbatSample_t sample) {
    if (sample == VBAT_SAMPLE_NONPOSITIVE) counts->nonpositive++;
    if (sample == VBAT_SAMPLE_HIGH) counts->high++;
    if (sample == VBAT_SAMPLE_NONFINITE) counts->nonfinite++;
}
