// Closed-loop simulation: the real LineSensor, Pid and mixDrive code drive the kinematic
// model in lib/Simulation, using the gains shipped in include/tuning.h.
// It catches tuning or sign mistakes (e.g. a correction that steers away from the
// line) before the robot ever touches a track.

#include <math.h>
#include <unity.h>

#include "Simulation.h"
#include "tuning.h"

void setUp() {}
void tearDown() {}

namespace {

Scenario onStraight(float offset, float headingDeg, float seconds = 2.0f) {
    Scenario s = {"straight", offset, headingDeg, tracks::straight(), seconds};
    return s;
}

// The historical 3 m straight from the first version of this test, so the 2 s runs
// never reach the end of the track.
const TrackSegment LONG_STRAIGHT[] = {{3.0f, 0.0f}};
Scenario onLongStraight(float offset, float headingDeg) {
    Scenario s = {"long straight", offset, headingDeg, Track{LONG_STRAIGHT, 1}, 2.0f};
    return s;
}

// Constant curvature for the whole run (the original "curve" test)
const TrackSegment RIGHT_CIRCLE[] = {{10.0f, 1.0f / 0.3f}};
const TrackSegment LEFT_CIRCLE[] = {{10.0f, -1.0f / 0.3f}};

RobotModel realistic() {
    RobotModel m;
    m.sensorNoise = 20.0f;
    m.actuationDelay = 0.012f;
    return m;
}

}  // namespace

void test_centred_robot_stays_centred() {
    const SimMetrics r = simulate(RobotModel(), ControllerConfig::shipped(), onLongStraight(0.0f, 0.0f));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, r.timeLost);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, r.finalOffset);
}

void test_converges_from_a_lateral_offset() {
    const SimMetrics r = simulate(RobotModel(), ControllerConfig::shipped(), onLongStraight(0.015f, 0.0f));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, r.timeLost);
    TEST_ASSERT_TRUE(r.finalOffset < 0.002f);
    TEST_ASSERT_TRUE(r.maxLateError < 0.1f);
    TEST_ASSERT_TRUE(r.settlingTime > 0.0f && r.settlingTime < 1.5f);
    TEST_ASSERT_TRUE(r.overshoot < 0.005f);  // less than 5 mm past the line
}

void test_recovers_from_a_heading_error() {
    const SimMetrics r = simulate(RobotModel(), ControllerConfig::shipped(), onLongStraight(0.0f, -20.0f));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, r.timeLost);
    TEST_ASSERT_TRUE(r.finalOffset < 0.002f);
}

void test_follows_a_curve_in_both_directions() {
    const ControllerConfig c = ControllerConfig::shipped();
    const Scenario right = {"right", 0.0f, 0.0f, Track{RIGHT_CIRCLE, 1}, 3.0f};
    const Scenario left = {"left", 0.0f, 0.0f, Track{LEFT_CIRCLE, 1}, 3.0f};
    const SimMetrics r = simulate(RobotModel(), c, right);
    const SimMetrics l = simulate(RobotModel(), c, left);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, r.timeLost);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, l.timeLost);
    // steady-state error of a P-D controller on a curve stays well inside the sensor bar
    TEST_ASSERT_TRUE(r.maxLateError < 0.5f);
    TEST_ASSERT_TRUE(l.maxLateError < 0.5f);
    // and the model is symmetric
    TEST_ASSERT_FLOAT_WITHIN(0.01f, r.rmsError, l.rmsError);
}

void test_without_control_the_robot_leaves_the_line() {
    // Sanity check of the model itself: with zero gains the same start drifts off
    ControllerConfig off = ControllerConfig::shipped();
    off.kp = off.ki = off.kd = 0.0f;
    const SimMetrics r = simulate(RobotModel(), off, onLongStraight(0.0f, -20.0f));
    TEST_ASSERT_TRUE(r.timeLost > 0.0f);
}

void test_shipped_tuning_completes_every_scenario_of_the_suite() {
    Scenario suite[8];
    const uint8_t n = standardScenarios(suite, 8);
    TEST_ASSERT_EQUAL_UINT8(6, n);
    for (uint8_t i = 0; i < n; i++) {
        const SimMetrics r = simulate(RobotModel(), ControllerConfig::shipped(), suite[i]);
        TEST_ASSERT_TRUE_MESSAGE(r.completed, suite[i].name);
        TEST_ASSERT_EQUAL_FLOAT_MESSAGE(0.0f, r.timeLost, suite[i].name);
        TEST_ASSERT_TRUE_MESSAGE(r.maxOffset < 0.02f, suite[i].name);  // within the tape width
    }
}

void test_shipped_tuning_survives_noise_and_delay() {
    // 20 ADC counts of noise and 12 ms of actuation delay: still never loses the line
    Scenario suite[8];
    const uint8_t n = standardScenarios(suite, 8);
    for (uint8_t i = 0; i < n; i++) {
        const SimMetrics r = simulate(realistic(), ControllerConfig::shipped(), suite[i]);
        TEST_ASSERT_TRUE_MESSAGE(r.completed, suite[i].name);
        TEST_ASSERT_EQUAL_FLOAT_MESSAGE(0.0f, r.timeLost, suite[i].name);
    }
}

void test_excessive_delay_destabilises_the_loop() {
    // Model sanity check: 120 ms between sensing and acting makes the same gains oscillate
    RobotModel laggy;
    laggy.actuationDelay = 0.12f;
    const SimMetrics ok = simulate(RobotModel(), ControllerConfig::shipped(), onStraight(0.015f, 0.0f, 5.0f));
    const SimMetrics bad = simulate(laggy, ControllerConfig::shipped(), onStraight(0.015f, 0.0f, 5.0f));
    TEST_ASSERT_TRUE(bad.rmsError > 2.0f * ok.rmsError);
}

void test_derivative_time_constant_variant_still_tracks() {
    // Same tuning with the dt-independent derivative filter (tau = 4 ms ~ coefficient 0.3 at 250 Hz)
    ControllerConfig c = ControllerConfig::shipped();
    c.derivativeTau = 0.0017f;
    const SimMetrics base = simulate(RobotModel(), ControllerConfig::shipped(), onLongStraight(0.015f, 0.0f));
    const SimMetrics tau = simulate(RobotModel(), c, onLongStraight(0.015f, 0.0f));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, tau.timeLost);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, base.rmsError, tau.rmsError);
}

int main(int, char**) {
    UNITY_BEGIN();
    RUN_TEST(test_centred_robot_stays_centred);
    RUN_TEST(test_converges_from_a_lateral_offset);
    RUN_TEST(test_recovers_from_a_heading_error);
    RUN_TEST(test_follows_a_curve_in_both_directions);
    RUN_TEST(test_without_control_the_robot_leaves_the_line);
    RUN_TEST(test_shipped_tuning_completes_every_scenario_of_the_suite);
    RUN_TEST(test_shipped_tuning_survives_noise_and_delay);
    RUN_TEST(test_excessive_delay_destabilises_the_loop);
    RUN_TEST(test_derivative_time_constant_variant_still_tracks);
    return UNITY_END();
}
