#include "Simulation.h"

#include <math.h>

#include "Drive.h"
#include "LineSensor.h"
#include "tuning.h"

namespace {

const float PI_F = 3.14159265f;
const float SETTLED_OFFSET = 0.002f;  // m

// ---------------------------------------------------------------- tracks

const TrackSegment STRAIGHT[] = {{1.0f, 0.0f}};
const TrackSegment RIGHT_CURVE[] = {{0.5f, 0.0f}, {1.5f * PI_F * 0.3f, 1.0f / 0.3f}};
const TrackSegment LEFT_CURVE[] = {{0.5f, 0.0f}, {1.5f * PI_F * 0.3f, -1.0f / 0.3f}};
const TrackSegment S_CURVE[] = {
    {0.3f, 0.0f},
    {0.5f * PI_F * 0.25f, 1.0f / 0.25f},
    {PI_F * 0.25f, -1.0f / 0.25f},
    {PI_F * 0.25f, 1.0f / 0.25f},
    {0.5f * PI_F * 0.25f, -1.0f / 0.25f},
    {0.3f, 0.0f},
};
const TrackSegment COMPETITION[] = {
    {1.0f, 0.0f},                          // start straight
    {PI_F * 0.3f, 1.0f / 0.3f},            // 180 deg right, R = 0.3 m
    {0.8f, 0.0f},
    {0.5f * PI_F * 0.3f, -1.0f / 0.3f},    // 90 deg left
    {PI_F * 0.2f, 1.0f / 0.2f},            // tight 180 deg right, R = 0.2 m
    {0.6f, 0.0f},
    {0.3f, -1.0f / 0.25f},                 // chicane
    {0.3f, 1.0f / 0.25f},
    {0.5f, 0.0f},
    {0.5f * PI_F * 0.3f, 1.0f / 0.3f},     // 90 deg right
    {1.2f, 0.0f},                          // finish straight
};

template <uint8_t N>
Track makeTrack(const TrackSegment (&segments)[N]) {
    Track t;
    t.segments = segments;
    t.count = N;
    return t;
}

// ---------------------------------------------------------------- noise

// xorshift32 + Box-Muller: deterministic Gaussian noise for reproducible runs
struct Noise {
    uint32_t state;
    explicit Noise(uint32_t seed) : state(seed ? seed : 0x9E3779B9u) {}
    float uniform() {
        state ^= state << 13;
        state ^= state >> 17;
        state ^= state << 5;
        return (static_cast<float>(state >> 8) + 0.5f) / 16777216.0f;  // (0, 1)
    }
    float gaussian() {
        const float u1 = uniform(), u2 = uniform();
        return sqrtf(-2.0f * logf(u1)) * cosf(2.0f * PI_F * u2);
    }
};

// ---------------------------------------------------------------- sensing

// Fraction of one sensor's aperture covered by the tape, from its lateral distance to the line
float coverage(const RobotModel& m, float distanceToLine) {
    const float lo = fabsf(distanceToLine) - m.sensorAperture / 2.0f;
    const float hi = fabsf(distanceToLine) + m.sensorAperture / 2.0f;
    const float overlap = fminf(hi, m.lineWidth / 2.0f) - fmaxf(lo, -m.lineWidth / 2.0f);
    if (overlap <= 0.0f) return 0.0f;
    return fminf(overlap / m.sensorAperture, 1.0f);
}

uint16_t toAdc(float value) {
    if (value < 0.0f) return 0;
    if (value > 1023.0f) return 1023;
    return static_cast<uint16_t>(value);
}

// Raw ADC values for a sensor bar whose centre is `barOffset` metres right of the line
void sense(const RobotModel& m, float barOffset, float heading, uint16_t* raw, Noise* noise) {
    const float span = static_cast<float>(m.black - m.white);
    for (uint8_t i = 0; i < m.sensors; i++) {
        const float lateral = (i - (m.sensors - 1) / 2.0f) * m.sensorPitch;  // + = right side of the bar
        const float distance = barOffset + lateral * cosf(heading);
        float value = m.white + span * coverage(m, distance);
        if (noise != nullptr && m.sensorNoise > 0.0f) value += m.sensorNoise * noise->gaussian();
        raw[i] = toAdc(value);
    }
}

// Same sweep the firmware does while spinning in place: every sensor sees tape and floor.
LineSensor calibratedSensor(const RobotModel& m) {
    LineSensor sensor(m.sensors);
    uint16_t raw[LineSensor::MAX_SENSORS];
    for (float x = -0.08f; x <= 0.08f; x += 0.001f) {
        sense(m, x, 0.0f, raw, nullptr);
        sensor.calibrate(raw);
    }
    return sensor;
}

Pid makePid(const ControllerConfig& c) {
    Pid pid(c.kp, c.ki, c.kd, -c.maxSpeed, c.maxSpeed, c.derivativeFilter);
    pid.setAntiWindup(c.antiWindup, c.trackingGain);
    pid.setDerivativeTimeConstant(c.derivativeTau);
    return pid;
}

// Plant state relative to the path
struct State {
    float offset, heading, leftSpeed, rightSpeed, distance;
};

State initialState(const RobotModel& m, const ControllerConfig& c, const Scenario& s) {
    const float cruise = c.baseSpeed * m.speedAtFullPwm / 255.0f;
    return State{s.initialOffset, s.initialHeadingDeg * PI_F / 180.0f, cruise, cruise, 0.0f};
}

float barOffsetOf(const RobotModel& m, const State& st, const Track& track) {
    // The path keeps curving between the axle and the sensor bar
    const float k = track.curvatureAt(st.distance + m.lookahead / 2.0f);
    return st.offset + m.lookahead * sinf(st.heading) - k * m.lookahead * m.lookahead / 2.0f;
}

void stepPlant(const RobotModel& m, State& st, const MotorSpeeds& pwm, float curvature, float dt) {
    // Motors: first-order response towards the commanded speed
    const float alpha = dt / (m.motorTimeConstant + dt);
    st.leftSpeed += alpha * (pwm.left * m.speedAtFullPwm / 255.0f - st.leftSpeed);
    st.rightSpeed += alpha * (pwm.right * m.speedAtFullPwm / 255.0f - st.rightSpeed);

    // Differential-drive kinematics relative to the path (Frenet frame)
    const float v = (st.leftSpeed + st.rightSpeed) / 2.0f;
    const float omega = (st.leftSpeed - st.rightSpeed) / m.wheelbase;
    const float along = v * cosf(st.heading) / (1.0f - curvature * st.offset);
    st.offset += v * sinf(st.heading) * dt;
    st.heading += (omega - curvature * along) * dt;
    st.distance += along * dt;
}

// Fixed-length FIFO of motor commands: models the actuation delay
struct DelayLine {
    static const int CAPACITY = 64;
    MotorSpeeds buffer[CAPACITY];
    int length, head;
    DelayLine(float delay, float dt, MotorSpeeds initial) : head(0) {
        int steps = dt > 0.0f ? static_cast<int>(delay / dt + 0.5f) : 0;
        if (steps < 0) steps = 0;
        if (steps > CAPACITY) steps = CAPACITY;
        length = steps;
        for (int i = 0; i < CAPACITY; i++) buffer[i] = initial;
    }
    MotorSpeeds push(const MotorSpeeds& command) {
        if (length == 0) return command;
        const MotorSpeeds out = buffer[head];
        buffer[head] = command;
        head = (head + 1) % length;
        return out;
    }
};

float sign(float x) {
    return x > 0.0f ? 1.0f : (x < 0.0f ? -1.0f : 0.0f);
}

}  // namespace

// ---------------------------------------------------------------- public API

ControllerConfig ControllerConfig::shipped() {
    ControllerConfig c;
    c.kp = KP;
    c.ki = KI;
    c.kd = KD;
    c.derivativeFilter = DERIVATIVE_FILTER;
    c.derivativeTau = 0.0f;
    c.antiWindup = AntiWindup::Conditional;
    c.trackingGain = 0.0f;
    c.baseSpeed = BASE_SPEED;
    c.maxSpeed = MAX_SPEED;
    c.loopPeriod = LOOP_PERIOD_MS / 1000.0f;
    return c;
}

float Track::length() const {
    float total = 0.0f;
    for (uint8_t i = 0; i < count; i++) total += segments[i].length;
    return total;
}

float Track::curvatureAt(float s) const {
    float start = 0.0f;
    for (uint8_t i = 0; i < count; i++) {
        if (s < start + segments[i].length) return s < start ? 0.0f : segments[i].curvature;
        start += segments[i].length;
    }
    return 0.0f;
}

namespace tracks {
Track straight() { return makeTrack(STRAIGHT); }
Track rightCurve() { return makeTrack(RIGHT_CURVE); }
Track leftCurve() { return makeTrack(LEFT_CURVE); }
Track sCurve() { return makeTrack(S_CURVE); }
Track competition() { return makeTrack(COMPETITION); }
}  // namespace tracks

uint8_t standardScenarios(Scenario* out, uint8_t max) {
    const Scenario all[] = {
        {"offset_15mm", 0.015f, 0.0f, tracks::straight(), 6.0f},
        {"heading_-20deg", 0.0f, -20.0f, tracks::straight(), 6.0f},
        {"curve_right_r0.3", 0.0f, 0.0f, tracks::rightCurve(), 12.0f},
        {"curve_left_r0.3", 0.0f, 0.0f, tracks::leftCurve(), 12.0f},
        {"s_curve_r0.25", 0.0f, 0.0f, tracks::sCurve(), 12.0f},
        {"competition_lap", 0.005f, 5.0f, tracks::competition(), 40.0f},
    };
    const uint8_t n = sizeof(all) / sizeof(all[0]);
    uint8_t written = 0;
    for (uint8_t i = 0; i < n && written < max; i++) out[written++] = all[i];
    return written;
}

SimMetrics simulate(const RobotModel& model, const ControllerConfig& controller, const Scenario& scenario,
                    TelemetryFn telemetry, void* context, uint32_t noiseSeed) {
    LineSensor sensor = calibratedSensor(model);
    Pid pid = makePid(controller);
    Noise noise(noiseSeed);
    uint16_t raw[LineSensor::MAX_SENSORS];
    State st = initialState(model, controller, scenario);
    DelayLine delay(model.actuationDelay, controller.loopPeriod, MotorSpeeds{controller.baseSpeed, controller.baseSpeed});

    SimMetrics r = {false, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, -1.0f, 0.0f, 0.0f, 0.0f};
    const float dt = controller.loopPeriod;
    const float trackLength = scenario.track.length();
    const int maxSteps = static_cast<int>(scenario.timeout / dt);
    const float side = scenario.initialOffset != 0.0f ? sign(scenario.initialOffset)
                                                      : sign(scenario.initialHeadingDeg);
    float sumSquares = 0.0f, sumEffort = 0.0f, sumSlew = 0.0f, previousCorrection = 0.0f;
    float lastUnsettled = 0.0f;
    int step = 0;

    for (; step < maxSteps; step++) {
        const float t = step * dt;
        sense(model, barOffsetOf(model, st, scenario.track), st.heading, raw, &noise);
        const LineReading line = sensor.read(raw);
        const float correction = pid.update(line.error, dt);
        const MotorSpeeds pwm = mixDrive(controller.baseSpeed, correction, controller.maxSpeed);

        if (!line.found) r.timeLost += dt;
        if (step > maxSteps / 2 && fabsf(line.error) > r.maxLateError) r.maxLateError = fabsf(line.error);
        sumSquares += line.error * line.error;
        sumEffort += fabsf(correction);
        if (step > 0) sumSlew += fabsf(correction - previousCorrection);
        previousCorrection = correction;

        if (telemetry != nullptr) {
            const PidTerms& terms = pid.lastTerms();
            const TelemetrySample sample = {t,       st.distance, st.offset,  st.heading * 180.0f / PI_F,
                                            scenario.track.curvatureAt(st.distance),
                                            line.error, line.found, terms.proportional, terms.integral,
                                            terms.derivative, correction, pwm.left, pwm.right};
            telemetry(sample, context);
        }

        stepPlant(model, st, delay.push(pwm), scenario.track.curvatureAt(st.distance), dt);

        const float absOffset = fabsf(st.offset);
        r.iae += absOffset * dt;
        if (absOffset > r.maxOffset) r.maxOffset = absOffset;
        if (absOffset >= SETTLED_OFFSET) lastUnsettled = t + dt;
        if (side != 0.0f && -side * st.offset > r.overshoot) r.overshoot = -side * st.offset;

        if (st.distance >= trackLength) {
            r.completed = true;
            step++;
            break;
        }
    }

    const float steps = step > 0 ? static_cast<float>(step) : 1.0f;
    r.lapTime = step * dt;
    r.distance = st.distance;
    r.rmsError = sqrtf(sumSquares / steps);
    r.meanEffort = sumEffort / steps;
    r.meanSlew = step > 1 ? sumSlew / (steps - 1.0f) : 0.0f;
    r.finalOffset = fabsf(st.offset);
    r.settlingTime = r.finalOffset < SETTLED_OFFSET ? lastUnsettled : -1.0f;
    return r;
}

float tuningCost(const SimMetrics& m, int16_t maxSpeed) {
    const float chatter = maxSpeed > 0 ? m.meanSlew / maxSpeed : 0.0f;
    return m.rmsError + 2.0f * chatter + 2.0f * m.timeLost + (m.completed ? 0.0f : 1.0f);
}

float suiteCost(const RobotModel& model, const ControllerConfig& controller, const Scenario* scenarios,
                uint8_t count) {
    float total = 0.0f;
    for (uint8_t i = 0; i < count; i++)
        total += tuningCost(simulate(model, controller, scenarios[i]), controller.maxSpeed);
    return total;
}

RelayResult relayExperiment(const RobotModel& model, const ControllerConfig& controller, float relayAmplitude,
                            float hysteresis, float seconds) {
    LineSensor sensor = calibratedSensor(model);
    uint16_t raw[LineSensor::MAX_SENSORS];
    const Scenario scenario = {"relay", 0.005f, 0.0f, tracks::straight(), seconds};
    State st = initialState(model, controller, scenario);
    const float dt = controller.loopPeriod;
    const int steps = static_cast<int>(seconds / dt);
    DelayLine delay(model.actuationDelay, dt, MotorSpeeds{controller.baseSpeed, controller.baseSpeed});

    float u = relayAmplitude;
    float previousError = 0.0f;
    float lastCrossing = -1.0f, periodSum = 0.0f;
    int crossings = 0;
    float peakMax = -2.0f, peakMin = 2.0f;
    bool lost = false;

    for (int step = 0; step < steps; step++) {
        const float t = step * dt;
        sense(model, barOffsetOf(model, st, scenario.track), st.heading, raw, nullptr);
        const LineReading line = sensor.read(raw);
        if (!line.found) lost = true;

        // Relay with hysteresis: switch only after the error crosses the band
        if (line.error > hysteresis) u = relayAmplitude;
        else if (line.error < -hysteresis) u = -relayAmplitude;

        // Measure only the second half, after the transient has died out
        if (step > steps / 2) {
            if (line.error > peakMax) peakMax = line.error;
            if (line.error < peakMin) peakMin = line.error;
            if (previousError < 0.0f && line.error >= 0.0f) {
                if (lastCrossing >= 0.0f) {
                    periodSum += t - lastCrossing;
                    crossings++;
                }
                lastCrossing = t;
            }
        }
        previousError = line.error;

        stepPlant(model, st, delay.push(mixDrive(controller.baseSpeed, u, controller.maxSpeed)), 0.0f, dt);
    }

    RelayResult r = {false, 0.0f, 0.0f, 0.0f};
    if (lost || crossings < 2) return r;
    r.amplitude = (peakMax - peakMin) / 2.0f;
    r.period = periodSum / crossings;
    if (r.amplitude <= 0.0f) return r;
    r.ultimateGain = 4.0f * relayAmplitude / (PI_F * r.amplitude);
    r.oscillated = true;
    return r;
}

int16_t maxSafeSpeed(const RobotModel& model, ControllerConfig controller, const Scenario* scenarios,
                     uint8_t count, int16_t step) {
    int16_t best = 0;
    if (step <= 0) return 0;
    for (int16_t speed = step; speed <= controller.maxSpeed; speed = static_cast<int16_t>(speed + step)) {
        controller.baseSpeed = speed;
        for (uint8_t i = 0; i < count; i++) {
            if (simulate(model, controller, scenarios[i]).timeLost > 0.0f) return best;
        }
        best = speed;
    }
    return best;
}
