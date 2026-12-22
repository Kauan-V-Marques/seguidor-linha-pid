#pragma once

// Host-side simulation of the robot on a track (never built into the firmware).
//
// The real LineSensor, Pid and mixDrive code drive a kinematic model of a small
// differential-drive line follower: sensor bar geometry, tape width, optional sensor
// noise, first-order motor lag and path-relative (Frenet) kinematics. It is used by the
// closed-loop tests, by the auto-tuners and by tools/pid_tuner to export telemetry CSV.

#include <stdint.h>

#include "Pid.h"

struct RobotModel {
    uint8_t sensors = 6;
    float sensorPitch = 0.009525f;     // m, QTR-8A spacing (3/8")
    float sensorAperture = 0.006f;     // m, width of floor each sensor "sees"
    float lineWidth = 0.019f;          // m, electrical tape
    float lookahead = 0.06f;           // m, sensor bar ahead of the wheel axle
    float wheelbase = 0.12f;           // m
    float speedAtFullPwm = 0.6f;       // m/s at PWM 255
    float motorTimeConstant = 0.05f;   // s, first-order motor lag
    float sensorNoise = 0.0f;          // ADC counts (standard deviation), 0 = ideal
    float actuationDelay = 0.0f;       // s between reading the sensors and the motors reacting
                                       // (ADC time, PWM update, driver); at most 64 loop periods
    uint16_t white = 100;              // raw ADC value on the floor
    uint16_t black = 900;              // raw ADC value on the tape
};

struct ControllerConfig {
    float kp, ki, kd;
    float derivativeFilter;            // fixed coefficient (see Pid)
    float derivativeTau;               // s, 0 = use the coefficient
    AntiWindup antiWindup;
    float trackingGain;                // 1/s, BackCalculation only
    int16_t baseSpeed, maxSpeed;       // PWM
    float loopPeriod;                  // s

    // Gains, speeds and loop period shipped in include/tuning.h.
    static ControllerConfig shipped();
};

// A track is a sequence of constant-curvature segments (1/radius, + = turning right).
struct TrackSegment {
    float length;     // m
    float curvature;  // 1/m
};

struct Track {
    const TrackSegment* segments;
    uint8_t count;

    float length() const;
    // Curvature at arc length `s`; straight after the last segment.
    float curvatureAt(float s) const;
};

namespace tracks {
Track straight();          // 3 m straight
Track rightCurve();        // 0.5 m straight + 3/4 circle of radius 0.3 m to the right
Track leftCurve();         // the same to the left
Track sCurve();            // alternating 0.25 m radius arcs
Track competition();       // ~7.6 m lap: straights, 0.3 m and 0.2 m curves, chicane
}  // namespace tracks

struct Scenario {
    const char* name;
    float initialOffset;       // m, + = axle to the right of the line
    float initialHeadingDeg;   // + = pointing to the right of the line
    Track track;
    float timeout;             // s; the run also ends when the track is completed
};

// The suite used by the tuners and the benchmark (offset, heading, both curves, S, lap).
// Returns how many scenarios were written (at most `max`).
uint8_t standardScenarios(Scenario* out, uint8_t max);

struct TelemetrySample {
    float t;            // s
    float distance;     // m travelled along the track
    float offset;       // m, true lateral offset of the axle
    float headingDeg;
    float curvature;    // 1/m, track curvature at the robot
    float error;        // sensor error in [-1, 1] as seen by the controller
    bool lineFound;
    float p, i, d;      // PID terms
    float correction;   // PID output
    int16_t leftPwm, rightPwm;
};

typedef void (*TelemetryFn)(const TelemetrySample& sample, void* context);

struct SimMetrics {
    bool completed;       // reached the end of the track before the timeout
    float lapTime;        // s to complete the track (or the timeout)
    float distance;       // m travelled
    float timeLost;       // s with no sensor on the tape
    float rmsError;       // RMS of the sensor error
    float iae;            // integral of |offset| dt, m*s
    float maxOffset;      // m, max |offset|
    float maxLateError;   // max |sensor error| in the second half of the run
    float finalOffset;    // m, |offset| at the end
    float settlingTime;   // s after which |offset| stays below 2 mm; -1 if never
    float overshoot;      // m, largest offset on the opposite side of the initial one
    float meanEffort;     // mean |correction|, PWM
    float meanSlew;       // mean |correction change| per step, PWM (noise amplification)
};

// Runs one scenario. `telemetry` (optional) is called after every control step.
SimMetrics simulate(const RobotModel& model, const ControllerConfig& controller, const Scenario& scenario,
                    TelemetryFn telemetry = nullptr, void* context = nullptr, uint32_t noiseSeed = 1);

// Scalar cost used by the auto-tuners: tracking error, chatter, time off the line and
// unfinished tracks. Lower is better.
float tuningCost(const SimMetrics& metrics, int16_t maxSpeed);

// Sum of tuningCost over `count` scenarios.
float suiteCost(const RobotModel& model, const ControllerConfig& controller, const Scenario* scenarios,
                uint8_t count);

// Relay feedback experiment (Astrom-Hagglund): the PID is replaced by a relay of
// amplitude `relayAmplitude` (PWM) with hysteresis on the sensor error. The induced
// limit cycle gives the ultimate gain Ku = 4h / (pi * a) and the ultimate period Tu.
struct RelayResult {
    bool oscillated;     // a stable limit cycle was measured
    float amplitude;     // a, peak sensor error of the oscillation
    float period;        // Tu, s
    float ultimateGain;  // Ku, PWM per unit of error
};

RelayResult relayExperiment(const RobotModel& model, const ControllerConfig& controller, float relayAmplitude,
                            float hysteresis = 0.02f, float seconds = 4.0f);

// Largest base speed (PWM, step `step`) for which every scenario completes without
// losing the line. Returns 0 if even `step` fails.
int16_t maxSafeSpeed(const RobotModel& model, ControllerConfig controller, const Scenario* scenarios,
                     uint8_t count, int16_t step = 10);
