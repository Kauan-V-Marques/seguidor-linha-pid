// Closed-loop simulation: the real LineSensor, Pid and mixDrive code drive a simple
// kinematic model of the robot, using the gains shipped in include/tuning.h.
// It catches tuning or sign mistakes (e.g. a correction that steers away from the
// line) before the robot ever touches a track.

#include <math.h>
#include <unity.h>

#include "Drive.h"
#include "LineSensor.h"
#include "Pid.h"
#include "tuning.h"

void setUp() {}
void tearDown() {}

namespace {

// Physical model (typical small line follower; values in metres and seconds)
const uint8_t SENSORS = 6;
const float SENSOR_PITCH = 0.009525f;     // QTR-8A spacing (3/8")
const float SENSOR_APERTURE = 0.006f;     // width of floor each sensor "sees"
const float LINE_WIDTH = 0.019f;          // electrical tape
const float LOOKAHEAD = 0.06f;            // sensor bar ahead of the wheel axle
const float WHEELBASE = 0.12f;
const float SPEED_AT_FULL_PWM = 0.6f;     // m/s at PWM 255
const float MOTOR_TIME_CONSTANT = 0.05f;  // first-order motor lag
const float DT = LOOP_PERIOD_MS / 1000.0f;
const float PI_F = 3.14159265f;

// Path-relative (Frenet) state: offset of the axle from the line (+ = robot to the
// right of the line) and heading relative to the line (+ = turned to the right).
struct Robot {
    float offset;
    float heading;
    float leftSpeed;   // m/s, after the motor lag
    float rightSpeed;
};

// Fraction of one sensor's aperture covered by the tape, from its lateral distance to the line
float coverage(float distanceToLine) {
    const float lo = fabsf(distanceToLine) - SENSOR_APERTURE / 2.0f;
    const float hi = fabsf(distanceToLine) + SENSOR_APERTURE / 2.0f;
    const float overlap = fminf(hi, LINE_WIDTH / 2.0f) - fmaxf(lo, -LINE_WIDTH / 2.0f);
    if (overlap <= 0.0f) return 0.0f;
    return fminf(overlap / SENSOR_APERTURE, 1.0f);
}

// Raw ADC values (~100 on white, ~900 on black) for a sensor bar whose centre is
// `barOffset` metres to the right of the line.
void sense(float barOffset, float heading, uint16_t* raw) {
    for (uint8_t i = 0; i < SENSORS; i++) {
        const float lateral = (i - (SENSORS - 1) / 2.0f) * SENSOR_PITCH;  // + = right side of the bar
        const float distance = barOffset + lateral * cosf(heading);
        raw[i] = static_cast<uint16_t>(100.0f + 800.0f * coverage(distance));
    }
}

// Same sweep the firmware does while spinning in place: every sensor sees tape and floor.
LineSensor calibratedSensor() {
    LineSensor sensor(SENSORS);
    uint16_t raw[SENSORS];
    for (float x = -0.06f; x <= 0.06f; x += 0.001f) {
        sense(x, 0.0f, raw);
        sensor.calibrate(raw);
    }
    return sensor;
}

struct RunResult {
    bool lostLine;        // some step had no sensor on the tape
    float finalOffset;    // |offset| at the end, metres
    float maxLateError;   // largest |sensor error| in the second half of the run
};

// Runs the control loop for `seconds` on a path with curvature `curvature` (1/radius, + = right).
RunResult simulate(Robot robot, float curvature, float seconds, float kp = KP, float kd = KD) {
    LineSensor sensor = calibratedSensor();
    Pid pid(kp, KI, kd, -MAX_SPEED, MAX_SPEED, DERIVATIVE_FILTER);
    uint16_t raw[SENSORS];
    RunResult result = {false, 0.0f, 0.0f};

    const int steps = static_cast<int>(seconds / DT);
    for (int step = 0; step < steps; step++) {
        // The path keeps curving between the axle and the sensor bar
        const float barOffset = robot.offset + LOOKAHEAD * sinf(robot.heading) -
                                curvature * LOOKAHEAD * LOOKAHEAD / 2.0f;
        sense(barOffset, robot.heading, raw);
        const LineReading line = sensor.read(raw);
        if (!line.found) result.lostLine = true;
        if (step > steps / 2 && fabsf(line.error) > result.maxLateError) result.maxLateError = fabsf(line.error);

        const MotorSpeeds pwm = mixDrive(BASE_SPEED, pid.update(line.error, DT), MAX_SPEED);

        // Motors: first-order response towards the commanded speed
        const float alpha = DT / (MOTOR_TIME_CONSTANT + DT);
        robot.leftSpeed += alpha * (pwm.left * SPEED_AT_FULL_PWM / 255.0f - robot.leftSpeed);
        robot.rightSpeed += alpha * (pwm.right * SPEED_AT_FULL_PWM / 255.0f - robot.rightSpeed);

        // Differential-drive kinematics relative to the path
        const float v = (robot.leftSpeed + robot.rightSpeed) / 2.0f;
        const float omega = (robot.leftSpeed - robot.rightSpeed) / WHEELBASE;
        robot.offset += v * sinf(robot.heading) * DT;
        robot.heading += (omega - curvature * v) * DT;
    }
    result.finalOffset = fabsf(robot.offset);
    return result;
}

Robot startAt(float offset, float headingDegrees) {
    const float cruise = BASE_SPEED * SPEED_AT_FULL_PWM / 255.0f;
    Robot robot = {offset, headingDegrees * PI_F / 180.0f, cruise, cruise};
    return robot;
}

}  // namespace

void test_centred_robot_stays_centred() {
    const RunResult r = simulate(startAt(0.0f, 0.0f), 0.0f, 2.0f);
    TEST_ASSERT_FALSE(r.lostLine);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, r.finalOffset);
}

void test_converges_from_a_lateral_offset() {
    const RunResult r = simulate(startAt(0.015f, 0.0f), 0.0f, 2.0f);  // 15 mm to the right
    TEST_ASSERT_FALSE(r.lostLine);
    TEST_ASSERT_TRUE(r.finalOffset < 0.002f);
    TEST_ASSERT_TRUE(r.maxLateError < 0.1f);
}

void test_recovers_from_a_heading_error() {
    const RunResult r = simulate(startAt(0.0f, -20.0f), 0.0f, 2.0f);  // pointing 20 degrees left
    TEST_ASSERT_FALSE(r.lostLine);
    TEST_ASSERT_TRUE(r.finalOffset < 0.002f);
}

void test_follows_a_curve_in_both_directions() {
    const float radius = 0.3f;
    const RunResult right = simulate(startAt(0.0f, 0.0f), 1.0f / radius, 3.0f);
    const RunResult left = simulate(startAt(0.0f, 0.0f), -1.0f / radius, 3.0f);
    TEST_ASSERT_FALSE(right.lostLine);
    TEST_ASSERT_FALSE(left.lostLine);
    // steady-state error of a P-D controller on a curve stays well inside the sensor bar
    TEST_ASSERT_TRUE(right.maxLateError < 0.5f);
    TEST_ASSERT_TRUE(left.maxLateError < 0.5f);
}

void test_without_control_the_robot_leaves_the_line() {
    // Sanity check of the model itself: with zero gains the same start drifts off
    const RunResult r = simulate(startAt(0.0f, -20.0f), 0.0f, 2.0f, 0.0f, 0.0f);
    TEST_ASSERT_TRUE(r.lostLine);
}

int main(int, char**) {
    UNITY_BEGIN();
    RUN_TEST(test_centred_robot_stays_centred);
    RUN_TEST(test_converges_from_a_lateral_offset);
    RUN_TEST(test_recovers_from_a_heading_error);
    RUN_TEST(test_follows_a_curve_in_both_directions);
    RUN_TEST(test_without_control_the_robot_leaves_the_line);
    return UNITY_END();
}
