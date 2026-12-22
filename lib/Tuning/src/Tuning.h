#pragma once

// Gain tuning helpers (plain C++, no hardware and no simulation dependency).

#include <stdint.h>

struct PidGains {
    float kp, ki, kd;
};

// ---------------------------------------------------------------- Ziegler-Nichols

// Classic closed-loop rules from the ultimate gain Ku and period Tu (seconds).
enum class ZnRule : uint8_t {
    P,              // Kp = 0.50 Ku
    PI,             // Kp = 0.45 Ku, Ti = Tu / 1.2
    PD,             // Kp = 0.80 Ku, Td = Tu / 8
    ClassicPID,     // Kp = 0.60 Ku, Ti = Tu / 2, Td = Tu / 8
    SomeOvershoot,  // Kp = 0.33 Ku, Ti = Tu / 2, Td = Tu / 3
    NoOvershoot,    // Kp = 0.20 Ku, Ti = Tu / 2, Td = Tu / 3
};

// Converts to parallel-form gains (ki = Kp / Ti, kd = Kp * Td). Returns all zeros for
// non-positive or non-finite inputs.
PidGains zieglerNichols(float ultimateGain, float ultimatePeriod, ZnRule rule);

const char* znRuleName(ZnRule rule);

// ---------------------------------------------------------------- Twiddle

// Coordinate-descent search (a.k.a. "twiddle"): each parameter is nudged up and down by
// its step; a step grows by 10% after an improvement and shrinks by 10% otherwise. It
// needs no gradient, which suits a cost measured by running a simulation.
typedef float (*CostFunction)(const float* params, void* context);

struct TwiddleOptions {
    float tolerance = 1e-3f;      // stop when the sum of steps falls below this
    uint16_t maxIterations = 200; // full passes over all parameters
    bool nonNegative = true;      // clamp parameters at 0 (gains)
};

struct TwiddleResult {
    float bestCost;
    uint16_t iterations;
    uint32_t evaluations;
    bool converged;  // tolerance reached before maxIterations
};

const uint8_t TWIDDLE_MAX_PARAMS = 8;

// `params` holds the initial guess and receives the best parameters found; `steps` holds
// the initial step of each parameter (a 0 step freezes that parameter).
TwiddleResult twiddle(CostFunction cost, void* context, float* params, const float* steps, uint8_t count,
                      const TwiddleOptions& options = TwiddleOptions());
