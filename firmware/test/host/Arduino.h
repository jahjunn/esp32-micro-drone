#pragma once
#include <stdint.h>

enum { LOW = 0, OUTPUT = 1, INPUT = 2, ADC_11db = 3 };
inline void delay(unsigned) {}
void pinMode(uint8_t pin, int mode);
void digitalWrite(uint8_t pin, int value);
uint32_t ledcSetup(uint8_t channel, uint32_t hz, uint8_t bits);
void ledcAttachPin(uint8_t pin, uint8_t channel);
void ledcWrite(uint8_t channel, uint32_t duty);
inline void analogReadResolution(int) {}
inline void analogSetPinAttenuation(uint8_t, int) {}
uint32_t analogReadMilliVolts(uint8_t pin);
