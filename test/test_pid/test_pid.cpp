#include <math.h>
#include <unity.h>

#include "Pid.h"

void setUp() {}
void tearDown() {}

void test_proportional_only() {
    Pid pid(100.0f, 0.0f, 0.0f, -255.0f, 255.0f);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 50.0f, pid.update(0.5f, 0.01f));
    TEST_ASSERT_FLOAT_WITHIN(0.001f, -25.0f, pid.update(-0.25f, 0.01f));
}

void test_output_is_clamped() {
    Pid pid(1000.0f, 0.0f, 0.0f, -255.0f, 255.0f);
    TEST_ASSERT_EQUAL_FLOAT(255.0f, pid.update(1.0f, 0.01f));
    TEST_ASSERT_EQUAL_FLOAT(-255.0f, pid.update(-1.0f, 0.01f));
}

void test_integral_accumulates_error_over_time() {
    Pid pid(0.0f, 2.0f, 0.0f, -255.0f, 255.0f);
    float out = 0.0f;
    for (int i = 0; i < 10; i++) out = pid.update(0.5f, 0.1f);  // 2 x 0.5 x 1 s
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 1.0f, out);
}

void test_anti_windup_keeps_integral_inside_limits() {
    Pid pid(0.0f, 100.0f, 0.0f, -255.0f, 255.0f);
    for (int i = 0; i < 1000; i++) pid.update(1.0f, 0.1f);  // saturado por muito tempo
    TEST_ASSERT_EQUAL_FLOAT(255.0f, pid.integral());

    // Quando o erro troca de lado, a saída começa a cair já no primeiro passo
    const float out = pid.update(-1.0f, 0.1f);
    TEST_ASSERT_TRUE(out < 255.0f);
}

void test_derivative_reacts_to_change() {
    Pid pid(0.0f, 0.0f, 1.0f, -255.0f, 255.0f);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, pid.update(0.0f, 0.5f));  // primeira leitura: sem derivada
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 2.0f, pid.update(1.0f, 0.5f));  // (1 - 0) / 0.5
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, pid.update(1.0f, 0.5f));  // erro parado
}

void test_derivative_filter_smooths_spikes() {
    Pid raw(0.0f, 0.0f, 1.0f, -255.0f, 255.0f, 0.0f);
    Pid filtered(0.0f, 0.0f, 1.0f, -255.0f, 255.0f, 0.5f);
    raw.update(0.0f, 0.1f);
    filtered.update(0.0f, 0.1f);

    const float spikeRaw = raw.update(1.0f, 0.1f);
    const float spikeFiltered = filtered.update(1.0f, 0.1f);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 10.0f, spikeRaw);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 5.0f, spikeFiltered);
}

void test_reset_clears_memory() {
    Pid pid(0.0f, 10.0f, 1.0f, -255.0f, 255.0f);
    pid.update(1.0f, 0.1f);
    pid.update(0.5f, 0.1f);
    pid.reset();
    TEST_ASSERT_EQUAL_FLOAT(0.0f, pid.integral());
    TEST_ASSERT_EQUAL_FLOAT(0.0f, pid.update(0.0f, 0.1f));
}

void test_zero_dt_does_not_integrate_or_derive() {
    Pid pid(10.0f, 10.0f, 10.0f, -255.0f, 255.0f);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 5.0f, pid.update(0.5f, 0.0f));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, pid.integral());
}

void test_swapped_limits_are_fixed() {
    Pid pid(1000.0f, 0.0f, 0.0f, 255.0f, -255.0f);  // limites passados na ordem errada
    TEST_ASSERT_EQUAL_FLOAT(255.0f, pid.update(1.0f, 0.01f));
    TEST_ASSERT_EQUAL_FLOAT(-255.0f, pid.update(-1.0f, 0.01f));
}

void test_invalid_filter_does_not_diverge() {
    Pid pid(0.0f, 0.0f, 1.0f, -1000.0f, 1000.0f, 1.5f);  // filtro > 1 seria instável
    pid.update(0.0f, 0.1f);
    float out = 0.0f;
    for (int i = 0; i < 200; i++) out = pid.update((i % 2) ? 1.0f : 0.0f, 0.1f);
    TEST_ASSERT_TRUE(out > -1000.0f && out < 1000.0f);

    Pid negative(0.0f, 0.0f, 1.0f, -255.0f, 255.0f, -0.5f);  // tratado como sem filtro
    negative.update(0.0f, 0.1f);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 10.0f, negative.update(1.0f, 0.1f));
}

void test_non_finite_input_does_not_corrupt_state() {
    Pid pid(10.0f, 5.0f, 1.0f, -255.0f, 255.0f);
    pid.update(0.2f, 0.1f);
    const float integralBefore = pid.integral();

    const float outNan = pid.update(NAN, 0.1f);
    const float outInf = pid.update(0.2f, INFINITY);
    TEST_ASSERT_TRUE(isfinite(outNan));
    TEST_ASSERT_TRUE(isfinite(outInf));
    TEST_ASSERT_EQUAL_FLOAT(integralBefore, pid.integral());
    TEST_ASSERT_TRUE(isfinite(pid.derivative()));

    // Depois da amostra ruim, o controle continua respondendo normalmente
    TEST_ASSERT_TRUE(isfinite(pid.update(0.2f, 0.1f)));
    TEST_ASSERT_TRUE(pid.integral() > integralBefore);
}

void test_non_finite_gains_and_limits_are_sanitized() {
    Pid pid(NAN, INFINITY, -INFINITY, NAN, 255.0f);  // gains disabled, NaN limit becomes 0
    TEST_ASSERT_EQUAL_FLOAT(0.0f, pid.update(1.0f, 0.1f));

    Pid limited(1000.0f, 0.0f, 0.0f, -100.0f, NAN);  // NaN max becomes 0: output in [-100, 0]
    TEST_ASSERT_EQUAL_FLOAT(0.0f, limited.update(1.0f, 0.01f));
    TEST_ASSERT_EQUAL_FLOAT(-100.0f, limited.update(-1.0f, 0.01f));

    Pid tuned(10.0f, 0.0f, 0.0f, -255.0f, 255.0f);
    tuned.setGains(NAN, 0.0f, 0.0f);  // a bad value from a tuning UI must not produce NaN
    const float out = tuned.update(0.5f, 0.01f);
    TEST_ASSERT_TRUE(isfinite(out));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, out);
}

// ---------------------------------------------------------------- anti-windup strategies

// Saturates the controller for 2 s with a positive error, then flips the error and
// counts the steps until the output actually goes negative.
static int stepsToRecover(Pid& pid) {
    for (int i = 0; i < 200; i++) pid.update(1.0f, 0.01f);
    for (int i = 1; i <= 1000; i++) {
        if (pid.update(-0.2f, 0.01f) < 0.0f) return i;
    }
    return 1000;
}

void test_conditional_integration_stops_winding_up() {
    Pid clamp(200.0f, 500.0f, 0.0f, -255.0f, 255.0f);
    Pid conditional(200.0f, 500.0f, 0.0f, -255.0f, 255.0f);
    conditional.setAntiWindup(AntiWindup::Conditional);

    for (int i = 0; i < 200; i++) {
        clamp.update(1.0f, 0.01f);
        conditional.update(1.0f, 0.01f);
    }
    TEST_ASSERT_EQUAL_FLOAT(255.0f, clamp.integral());
    TEST_ASSERT_TRUE(clamp.lastTerms().saturated);  // 200 + 255 > 255
    // The integral grows 5 per step until P + I reaches the limit (200 + 55 = 255);
    // from then on integrating would push deeper into saturation, so it freezes
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 55.0f, conditional.integral());
    TEST_ASSERT_EQUAL_FLOAT(255.0f, conditional.lastTerms().output);
}

void test_anti_windup_strategies_recover_faster_than_clamp() {
    Pid clamp(200.0f, 500.0f, 0.0f, -255.0f, 255.0f);
    Pid conditional(200.0f, 500.0f, 0.0f, -255.0f, 255.0f);
    Pid back(200.0f, 500.0f, 0.0f, -255.0f, 255.0f);
    conditional.setAntiWindup(AntiWindup::Conditional);
    back.setAntiWindup(AntiWindup::BackCalculation, 20.0f);

    const int slow = stepsToRecover(clamp);
    TEST_ASSERT_TRUE(stepsToRecover(conditional) < slow);
    TEST_ASSERT_TRUE(stepsToRecover(back) < slow);
}

void test_back_calculation_bleeds_the_integral() {
    Pid pid(0.0f, 100.0f, 0.0f, -100.0f, 100.0f);
    pid.setAntiWindup(AntiWindup::BackCalculation, 50.0f);
    pid.setIntegralLimit(1000.0f);  // only the tracking feedback holds the integral back
    for (int i = 0; i < 20000; i++) pid.update(1.0f, 0.001f);
    // equilibrium: ki*e = kt*(i - outMax)  ->  i = 100 + 100/50 = 102, just above the limit
    // (101.9 with this step size), instead of winding up to the 1000 limit
    TEST_ASSERT_FLOAT_WITHIN(0.3f, 102.0f, pid.integral());
    TEST_ASSERT_EQUAL_FLOAT(100.0f, pid.lastTerms().output);
}

void test_anti_windup_setter_sanitizes_tracking_gain() {
    Pid pid(0.0f, 100.0f, 0.0f, -100.0f, 100.0f);
    pid.setAntiWindup(AntiWindup::BackCalculation, NAN);  // becomes 0: plain clamping
    TEST_ASSERT_TRUE(pid.antiWindup() == AntiWindup::BackCalculation);
    for (int i = 0; i < 500; i++) pid.update(1.0f, 0.01f);
    TEST_ASSERT_EQUAL_FLOAT(100.0f, pid.integral());
}

void test_integral_limit() {
    Pid pid(0.0f, 100.0f, 0.0f, -255.0f, 255.0f);
    pid.setIntegralLimit(40.0f);
    for (int i = 0; i < 100; i++) pid.update(1.0f, 0.1f);
    TEST_ASSERT_EQUAL_FLOAT(40.0f, pid.integral());
    for (int i = 0; i < 100; i++) pid.update(-1.0f, 0.1f);
    TEST_ASSERT_EQUAL_FLOAT(-40.0f, pid.integral());

    pid.setIntegralLimit(10.0f);  // shrinking the limit clamps the stored value right away
    TEST_ASSERT_EQUAL_FLOAT(-10.0f, pid.integral());
    pid.setIntegralLimit(-1.0f);  // invalid: back to the output limits
    for (int i = 0; i < 100; i++) pid.update(-1.0f, 0.1f);
    TEST_ASSERT_EQUAL_FLOAT(-255.0f, pid.integral());
}

// ---------------------------------------------------------------- derivative filter by time constant

void test_derivative_time_constant_matches_coefficient_at_fixed_dt() {
    // tau = 0.01 s at dt = 0.01 s is the same as a coefficient of 0.5
    Pid byCoefficient(0.0f, 0.0f, 1.0f, -1000.0f, 1000.0f, 0.5f);
    Pid byTau(0.0f, 0.0f, 1.0f, -1000.0f, 1000.0f);
    byTau.setDerivativeTimeConstant(0.01f);
    for (int i = 0; i < 20; i++) {
        const float e = (i % 3) * 0.3f;
        TEST_ASSERT_FLOAT_WITHIN(1e-3f, byCoefficient.update(e, 0.01f), byTau.update(e, 0.01f));
    }
}

void test_derivative_time_constant_is_independent_of_dt() {
    // A ramp sampled at 2 ms or 8 ms must converge to the same filtered slope in the
    // same time; a fixed coefficient would filter the 2 ms loop 4x harder.
    Pid fast(0.0f, 0.0f, 1.0f, -1000.0f, 1000.0f);
    Pid slow(0.0f, 0.0f, 1.0f, -1000.0f, 1000.0f);
    fast.setDerivativeTimeConstant(0.02f);
    slow.setDerivativeTimeConstant(0.02f);
    float outFast = 0.0f, outSlow = 0.0f;
    for (int i = 0; i <= 25; i++) outFast = fast.update(i * 0.002f * 5.0f, 0.002f);   // slope 5/s for 50 ms
    for (int i = 0; i <= 6; i++) outSlow = slow.update(i * 0.008f * 5.0f, 0.008f);
    // first-order response after 2.5 time constants: 5 * (1 - e^-2.5) = 4.59
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 4.59f, outFast);
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 4.59f, outSlow);
    TEST_ASSERT_FLOAT_WITHIN(0.5f, outFast, outSlow);

    // the same loops with a fixed coefficient diverge: 0.5 per step means a 4x shorter
    // time constant at 2 ms than at 8 ms
    Pid fastCoef(0.0f, 0.0f, 1.0f, -1000.0f, 1000.0f, 0.9f);
    Pid slowCoef(0.0f, 0.0f, 1.0f, -1000.0f, 1000.0f, 0.9f);
    float coefFast = 0.0f, coefSlow = 0.0f;
    for (int i = 0; i <= 25; i++) coefFast = fastCoef.update(i * 0.002f * 5.0f, 0.002f);
    for (int i = 0; i <= 6; i++) coefSlow = slowCoef.update(i * 0.008f * 5.0f, 0.008f);
    TEST_ASSERT_TRUE(fabsf(coefFast - coefSlow) > 1.0f);
}

// ---------------------------------------------------------------- output rate limit and telemetry

void test_output_rate_limit() {
    Pid pid(1000.0f, 0.0f, 0.0f, -255.0f, 255.0f);
    pid.setOutputRateLimit(1000.0f);  // at most 10 PWM per 10 ms step
    TEST_ASSERT_EQUAL_FLOAT(255.0f, pid.update(1.0f, 0.01f));  // first output is not limited
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 245.0f, pid.update(-1.0f, 0.01f));
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 235.0f, pid.update(-1.0f, 0.01f));
    pid.reset();
    TEST_ASSERT_EQUAL_FLOAT(-255.0f, pid.update(-1.0f, 0.01f));  // reset forgets the last output

    Pid unlimited(1000.0f, 0.0f, 0.0f, -255.0f, 255.0f);
    unlimited.setOutputRateLimit(-5.0f);  // invalid: disabled
    unlimited.update(1.0f, 0.01f);
    TEST_ASSERT_EQUAL_FLOAT(-255.0f, unlimited.update(-1.0f, 0.01f));
}

void test_last_terms_add_up_to_the_output() {
    Pid pid(50.0f, 20.0f, 2.0f, -255.0f, 255.0f);
    pid.update(0.1f, 0.01f);
    const float out = pid.update(0.3f, 0.01f);
    const PidTerms& t = pid.lastTerms();
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 15.0f, t.proportional);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, pid.integral(), t.integral);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, pid.derivative(), t.derivative);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, out, t.proportional + t.integral + t.derivative);
    TEST_ASSERT_EQUAL_FLOAT(out, t.output);
    TEST_ASSERT_FALSE(t.saturated);
    TEST_ASSERT_EQUAL_FLOAT(50.0f, pid.kp());
    TEST_ASSERT_EQUAL_FLOAT(20.0f, pid.ki());
    TEST_ASSERT_EQUAL_FLOAT(2.0f, pid.kd());
}

int main(int, char**) {
    UNITY_BEGIN();
    RUN_TEST(test_proportional_only);
    RUN_TEST(test_output_is_clamped);
    RUN_TEST(test_integral_accumulates_error_over_time);
    RUN_TEST(test_anti_windup_keeps_integral_inside_limits);
    RUN_TEST(test_derivative_reacts_to_change);
    RUN_TEST(test_derivative_filter_smooths_spikes);
    RUN_TEST(test_reset_clears_memory);
    RUN_TEST(test_zero_dt_does_not_integrate_or_derive);
    RUN_TEST(test_swapped_limits_are_fixed);
    RUN_TEST(test_invalid_filter_does_not_diverge);
    RUN_TEST(test_non_finite_input_does_not_corrupt_state);
    RUN_TEST(test_non_finite_gains_and_limits_are_sanitized);
    RUN_TEST(test_conditional_integration_stops_winding_up);
    RUN_TEST(test_anti_windup_strategies_recover_faster_than_clamp);
    RUN_TEST(test_back_calculation_bleeds_the_integral);
    RUN_TEST(test_anti_windup_setter_sanitizes_tracking_gain);
    RUN_TEST(test_integral_limit);
    RUN_TEST(test_derivative_time_constant_matches_coefficient_at_fixed_dt);
    RUN_TEST(test_derivative_time_constant_is_independent_of_dt);
    RUN_TEST(test_output_rate_limit);
    RUN_TEST(test_last_terms_add_up_to_the_output);
    return UNITY_END();
}
