// The simulation library itself: tracks, determinism, telemetry, metrics, relay test,
// max-speed search and auto-tuning on top of it.

#include <math.h>
#include <string.h>
#include <unity.h>

#include "Simulation.h"
#include "Tuning.h"

void setUp() {}
void tearDown() {}

namespace {

struct Recorder {
    int samples = 0;
    float lastT = -1.0f;
    bool monotonic = true;
    bool consistent = true;
    float maxCurvature = 0.0f;
};

void record(const TelemetrySample& s, void* context) {
    Recorder* r = static_cast<Recorder*>(context);
    if (s.t <= r->lastT) r->monotonic = false;
    r->lastT = s.t;
    r->samples++;
    if (fabsf(s.p + s.i + s.d - s.correction) > 0.01f && fabsf(s.correction) < 254.0f) r->consistent = false;
    if (fabsf(s.curvature) > r->maxCurvature) r->maxCurvature = fabsf(s.curvature);
}

RobotModel noisy() {
    RobotModel m;
    m.sensorNoise = 20.0f;
    return m;
}

float suiteOf(const float* p, void* context) {
    const Scenario* suite = static_cast<const Scenario*>(context);
    ControllerConfig c = ControllerConfig::shipped();
    c.kp = p[0] * 100.0f;
    c.kd = p[1] * 10.0f;
    return suiteCost(noisy(), c, suite, 6);
}

}  // namespace

void test_track_length_and_curvature_lookup() {
    const Track right = tracks::rightCurve();
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 0.5f + 1.5f * 3.14159265f * 0.3f, right.length());
    TEST_ASSERT_EQUAL_FLOAT(0.0f, right.curvatureAt(0.25f));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 1.0f / 0.3f, right.curvatureAt(1.0f));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, right.curvatureAt(100.0f));  // straight after the end
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, -1.0f / 0.3f, tracks::leftCurve().curvatureAt(1.0f));

    const Track lap = tracks::competition();
    TEST_ASSERT_TRUE(lap.length() > 7.0f && lap.length() < 8.5f);
    TEST_ASSERT_TRUE(tracks::sCurve().count == 6);
}

void test_standard_scenarios() {
    Scenario suite[8];
    TEST_ASSERT_EQUAL_UINT8(6, standardScenarios(suite, 8));
    TEST_ASSERT_EQUAL_STRING("offset_15mm", suite[0].name);
    TEST_ASSERT_EQUAL_STRING("competition_lap", suite[5].name);
    Scenario two[2];
    TEST_ASSERT_EQUAL_UINT8(2, standardScenarios(two, 2));  // never writes past `max`
}

void test_simulation_is_deterministic_per_seed() {
    Scenario suite[8];
    standardScenarios(suite, 8);
    const SimMetrics a = simulate(noisy(), ControllerConfig::shipped(), suite[0], nullptr, nullptr, 7);
    const SimMetrics b = simulate(noisy(), ControllerConfig::shipped(), suite[0], nullptr, nullptr, 7);
    const SimMetrics c = simulate(noisy(), ControllerConfig::shipped(), suite[0], nullptr, nullptr, 8);
    TEST_ASSERT_EQUAL_FLOAT(a.rmsError, b.rmsError);
    TEST_ASSERT_EQUAL_FLOAT(a.meanSlew, b.meanSlew);
    TEST_ASSERT_TRUE(a.meanSlew != c.meanSlew);

    // noise shows up as chatter in the controller output
    const SimMetrics clean = simulate(RobotModel(), ControllerConfig::shipped(), suite[0]);
    TEST_ASSERT_TRUE(a.meanSlew > 3.0f * clean.meanSlew);
}

void test_telemetry_is_reported_every_step() {
    Scenario suite[8];
    standardScenarios(suite, 8);
    Recorder rec;
    const SimMetrics m = simulate(RobotModel(), ControllerConfig::shipped(), suite[2], record, &rec);
    TEST_ASSERT_TRUE(m.completed);
    TEST_ASSERT_EQUAL_INT(static_cast<int>(m.lapTime / ControllerConfig::shipped().loopPeriod + 0.5f), rec.samples);
    TEST_ASSERT_TRUE(rec.monotonic);
    TEST_ASSERT_TRUE(rec.consistent);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 1.0f / 0.3f, rec.maxCurvature);
}

void test_metrics_of_a_lateral_offset() {
    const Scenario s = {"offset", 0.015f, 0.0f, tracks::straight(), 6.0f};
    const SimMetrics m = simulate(RobotModel(), ControllerConfig::shipped(), s);
    TEST_ASSERT_TRUE(m.completed);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 1.0f, m.distance);  // ends right at the end of the track
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.015f, m.maxOffset);
    TEST_ASSERT_TRUE(m.iae > 0.0f && m.iae < 0.015f * m.lapTime);
    TEST_ASSERT_TRUE(m.settlingTime > 0.0f && m.settlingTime < m.lapTime);
    TEST_ASSERT_TRUE(m.meanEffort > 0.0f);
}

void test_relay_experiment_finds_an_ultimate_gain() {
    const RelayResult r = relayExperiment(RobotModel(), ControllerConfig::shipped(), 60.0f);
    TEST_ASSERT_TRUE(r.oscillated);
    TEST_ASSERT_TRUE(r.amplitude > 0.0f && r.amplitude < 1.0f);
    TEST_ASSERT_TRUE(r.period > 0.02f && r.period < 2.0f);
    TEST_ASSERT_FLOAT_WITHIN(0.1f, 4.0f * 60.0f / (3.14159265f * r.amplitude), r.ultimateGain);

    // Ziegler-Nichols gains computed from it keep the robot on every scenario
    Scenario suite[8];
    const uint8_t n = standardScenarios(suite, 8);
    const PidGains g = zieglerNichols(r.ultimateGain, r.period, ZnRule::PD);
    ControllerConfig c = ControllerConfig::shipped();
    c.kp = g.kp;
    c.kd = g.kd;
    for (uint8_t i = 0; i < n; i++) TEST_ASSERT_EQUAL_FLOAT_MESSAGE(0.0f, simulate(RobotModel(), c, suite[i]).timeLost, suite[i].name);
}

void test_relay_that_loses_the_line_is_reported() {
    // A hysteresis band almost as wide as the sensor range switches too late and the
    // robot runs off the tape: no valid measurement
    const RelayResult r = relayExperiment(RobotModel(), ControllerConfig::shipped(), 100.0f, 0.8f, 4.0f);
    TEST_ASSERT_FALSE(r.oscillated);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, r.ultimateGain);
}

void test_max_safe_speed() {
    Scenario suite[8];
    const uint8_t n = standardScenarios(suite, 8);
    const int16_t shipped = maxSafeSpeed(RobotModel(), ControllerConfig::shipped(), suite, n, 25);
    TEST_ASSERT_TRUE(shipped >= ControllerConfig::shipped().baseSpeed);

    ControllerConfig weak = ControllerConfig::shipped();
    weak.kp = 25.0f;
    weak.kd = 0.0f;
    const int16_t weakSpeed = maxSafeSpeed(RobotModel(), weak, suite, n, 25);
    TEST_ASSERT_TRUE(weakSpeed < shipped);
    TEST_ASSERT_EQUAL_INT16(0, maxSafeSpeed(RobotModel(), weak, suite, n, 0));
}

void test_twiddle_improves_a_bad_tuning_in_simulation() {
    Scenario suite[8];
    standardScenarios(suite, 8);
    float params[2] = {0.5f, 0.0f};  // KP = 50, KD = 0: sluggish
    const float steps[2] = {0.5f, 0.3f};
    const float before = suiteOf(params, suite);
    TwiddleOptions options;
    options.maxIterations = 15;
    const TwiddleResult r = twiddle(suiteOf, suite, params, steps, 2, options);
    TEST_ASSERT_TRUE(r.bestCost < 0.8f * before);
    TEST_ASSERT_TRUE(params[0] * 100.0f > 50.0f);  // it raised KP
}

int main(int, char**) {
    UNITY_BEGIN();
    RUN_TEST(test_track_length_and_curvature_lookup);
    RUN_TEST(test_standard_scenarios);
    RUN_TEST(test_simulation_is_deterministic_per_seed);
    RUN_TEST(test_telemetry_is_reported_every_step);
    RUN_TEST(test_metrics_of_a_lateral_offset);
    RUN_TEST(test_relay_experiment_finds_an_ultimate_gain);
    RUN_TEST(test_relay_that_loses_the_line_is_reported);
    RUN_TEST(test_max_safe_speed);
    RUN_TEST(test_twiddle_improves_a_bad_tuning_in_simulation);
    return UNITY_END();
}
