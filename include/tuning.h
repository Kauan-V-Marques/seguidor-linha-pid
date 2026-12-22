#pragma once

// Controller gains and speeds. Hardware-independent on purpose: the firmware
// uses these values and the closed-loop simulation test (test/test_closed_loop)
// checks that the shipped tuning actually keeps the robot on the line.

#include <stdint.h>

// The sensor error goes from -1 to +1; the PID output is in PWM units.
// Tuning on the track: start with KP only, then raise KD until the robot stops weaving.
constexpr float KP = 140.0f;
constexpr float KI = 0.0f;
constexpr float KD = 6.0f;
constexpr float DERIVATIVE_FILTER = 0.3f;  // 0 = no filter, close to 1 = heavy filtering

constexpr int16_t BASE_SPEED = 150;  // 0..255
constexpr int16_t MAX_SPEED = 255;
constexpr int16_t SEARCH_SPEED = 110;
constexpr int16_t CALIBRATION_SPEED = 90;

constexpr uint16_t LOOP_PERIOD_MS = 4;  // 250 Hz
constexpr uint16_t TELEMETRY_PERIOD_MS = 50;
constexpr uint16_t DEBOUNCE_MS = 40;

// Compile-time sanity checks: a typo here should fail the build, not the robot.
static_assert(KP >= 0.0f && KI >= 0.0f && KD >= 0.0f, "PID gains must be non-negative");
static_assert(DERIVATIVE_FILTER >= 0.0f && DERIVATIVE_FILTER < 1.0f, "DERIVATIVE_FILTER must be in [0, 1)");
static_assert(MAX_SPEED > 0 && MAX_SPEED <= 255, "MAX_SPEED must fit an 8-bit PWM duty cycle");
static_assert(BASE_SPEED > 0 && BASE_SPEED <= MAX_SPEED, "BASE_SPEED must be in (0, MAX_SPEED]");
static_assert(SEARCH_SPEED > 0 && SEARCH_SPEED <= MAX_SPEED, "SEARCH_SPEED must be in (0, MAX_SPEED]");
static_assert(CALIBRATION_SPEED > 0 && CALIBRATION_SPEED <= MAX_SPEED, "CALIBRATION_SPEED must be in (0, MAX_SPEED]");
static_assert(LOOP_PERIOD_MS > 0, "LOOP_PERIOD_MS must be positive");
