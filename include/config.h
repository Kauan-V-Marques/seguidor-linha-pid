#pragma once

#include <stdint.h>

#include "tuning.h"

// ----------------------------------------------------------------------------
// Pins (TB6612FNG H-bridge + QTR-style analog reflectance sensor bar)
// ----------------------------------------------------------------------------
#if defined(ESP32)
const uint8_t SENSOR_PINS[] = {36, 39, 34, 35, 32, 33, 25, 26};
const uint8_t PIN_PWMA = 16, PIN_AIN1 = 17, PIN_AIN2 = 5;   // left motor
const uint8_t PIN_PWMB = 18, PIN_BIN1 = 19, PIN_BIN2 = 21;  // right motor
const uint8_t PIN_STBY = 22;
const uint8_t PIN_BUTTON = 0;  // on-board BOOT button
const uint8_t PIN_LED = 2;
#else  // Arduino Uno / Nano
const uint8_t SENSOR_PINS[] = {A0, A1, A2, A3, A4, A5};
const uint8_t PIN_PWMA = 5, PIN_AIN1 = 7, PIN_AIN2 = 8;
const uint8_t PIN_PWMB = 6, PIN_BIN1 = 4, PIN_BIN2 = 2;
const uint8_t PIN_STBY = 12;
const uint8_t PIN_BUTTON = 3;
const uint8_t PIN_LED = LED_BUILTIN;
#endif

constexpr uint8_t SENSOR_COUNT = sizeof(SENSOR_PINS) / sizeof(SENSOR_PINS[0]);
