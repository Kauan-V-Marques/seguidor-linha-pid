// Ziegler-Nichols rules and the twiddle optimizer, on known functions.

#include <math.h>
#include <unity.h>

#include "Tuning.h"

void setUp() {}
void tearDown() {}

void test_ziegler_nichols_classic_pid() {
    // Ku = 100, Tu = 0.5 s: Kp = 60, Ti = 0.25 s, Td = 0.0625 s
    const PidGains g = zieglerNichols(100.0f, 0.5f, ZnRule::ClassicPID);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 60.0f, g.kp);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 240.0f, g.ki);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 3.75f, g.kd);
}

void test_ziegler_nichols_other_rules() {
    const PidGains p = zieglerNichols(100.0f, 0.5f, ZnRule::P);
    const PidGains pi = zieglerNichols(100.0f, 0.5f, ZnRule::PI);
    const PidGains pd = zieglerNichols(100.0f, 0.5f, ZnRule::PD);
    const PidGains some = zieglerNichols(100.0f, 0.5f, ZnRule::SomeOvershoot);
    const PidGains none = zieglerNichols(100.0f, 0.5f, ZnRule::NoOvershoot);

    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 50.0f, p.kp);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, p.ki);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, p.kd);

    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 45.0f, pi.kp);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 108.0f, pi.ki);  // 45 / (0.5 / 1.2)
    TEST_ASSERT_EQUAL_FLOAT(0.0f, pi.kd);

    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 80.0f, pd.kp);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, pd.ki);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 5.0f, pd.kd);

    // the conservative rules have lower proportional gain
    TEST_ASSERT_TRUE(some.kp < 60.0f && none.kp < some.kp);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 20.0f, none.kp);
    TEST_ASSERT_TRUE(znRuleName(ZnRule::NoOvershoot)[0] != '?');
}

void test_ziegler_nichols_rejects_invalid_experiments() {
    const PidGains a = zieglerNichols(0.0f, 0.5f, ZnRule::ClassicPID);
    const PidGains b = zieglerNichols(100.0f, -1.0f, ZnRule::ClassicPID);
    const PidGains c = zieglerNichols(NAN, 0.5f, ZnRule::PI);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, a.kp + a.ki + a.kd);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, b.kp + b.ki + b.kd);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, c.kp + c.ki + c.kd);
}

namespace {
// (x - 3)^2 + 2 (y + 1)^2 + 0.5: minimum 0.5 at (3, -1)
float bowl(const float* p, void* calls) {
    (*static_cast<int*>(calls))++;
    return (p[0] - 3.0f) * (p[0] - 3.0f) + 2.0f * (p[1] + 1.0f) * (p[1] + 1.0f) + 0.5f;
}

float nanEverywhereButOrigin(const float* p, void*) {
    return (p[0] == 0.0f) ? 1.0f : NAN;
}
}  // namespace

void test_twiddle_finds_the_minimum_of_a_bowl() {
    float params[2] = {0.0f, 0.0f};
    const float steps[2] = {1.0f, 1.0f};
    int calls = 0;
    TwiddleOptions options;
    options.nonNegative = false;
    options.tolerance = 1e-4f;
    options.maxIterations = 1000;
    const TwiddleResult r = twiddle(bowl, &calls, params, steps, 2, options);

    TEST_ASSERT_TRUE(r.converged);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 3.0f, params[0]);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, -1.0f, params[1]);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 0.5f, r.bestCost);
    TEST_ASSERT_EQUAL_INT(static_cast<int>(r.evaluations), calls);
}

void test_twiddle_respects_non_negative_and_frozen_parameters() {
    float params[2] = {1.0f, 5.0f};
    const float steps[2] = {0.5f, 0.0f};  // second parameter frozen
    int calls = 0;
    TwiddleOptions options;  // nonNegative by default
    options.maxIterations = 500;
    twiddle(bowl, &calls, params, steps, 2, options);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 3.0f, params[0]);
    TEST_ASSERT_EQUAL_FLOAT(5.0f, params[1]);

    // the unconstrained minimum of y is -1: with nonNegative it stops at 0
    float clamped[2] = {3.0f, 2.0f};
    const float steps2[2] = {0.0f, 1.0f};
    twiddle(bowl, &calls, clamped, steps2, 2, options);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, clamped[1]);
}

void test_twiddle_stops_at_the_iteration_limit_and_survives_nan() {
    float params[1] = {0.0f};
    const float steps[1] = {1.0f};
    TwiddleOptions options;
    options.nonNegative = false;
    options.maxIterations = 3;
    options.tolerance = 0.0f;
    const TwiddleResult r = twiddle(nanEverywhereButOrigin, nullptr, params, steps, 1, options);
    TEST_ASSERT_FALSE(r.converged);
    TEST_ASSERT_EQUAL_UINT16(3, r.iterations);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, params[0]);  // NaN costs never win
    TEST_ASSERT_EQUAL_FLOAT(1.0f, r.bestCost);
}

int main(int, char**) {
    UNITY_BEGIN();
    RUN_TEST(test_ziegler_nichols_classic_pid);
    RUN_TEST(test_ziegler_nichols_other_rules);
    RUN_TEST(test_ziegler_nichols_rejects_invalid_experiments);
    RUN_TEST(test_twiddle_finds_the_minimum_of_a_bowl);
    RUN_TEST(test_twiddle_respects_non_negative_and_frozen_parameters);
    RUN_TEST(test_twiddle_stops_at_the_iteration_limit_and_survives_nan);
    return UNITY_END();
}
