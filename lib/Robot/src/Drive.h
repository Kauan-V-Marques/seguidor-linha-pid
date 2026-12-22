#pragma once

#include <math.h>
#include <stdint.h>

struct MotorSpeeds {
    int16_t left;
    int16_t right;
};

// Mixes the base speed with the PID correction: a positive correction (line to the right)
// speeds up the left wheel and slows down the right one, turning the robot right.
// A non-finite correction is treated as zero (casting NaN to an integer is undefined
// behaviour) and a non-positive maxSpeed stops both motors.
inline MotorSpeeds mixDrive(int16_t base, float correction, int16_t maxSpeed) {
    if (maxSpeed <= 0) return MotorSpeeds{0, 0};
    if (!isfinite(correction)) correction = 0.0f;

    auto limit = [maxSpeed](float value) -> int16_t {
        if (value > maxSpeed) return maxSpeed;
        if (value < -maxSpeed) return static_cast<int16_t>(-maxSpeed);
        return static_cast<int16_t>(value);
    };
    MotorSpeeds speeds;
    speeds.left = limit(base + correction);
    speeds.right = limit(base - correction);
    return speeds;
}
