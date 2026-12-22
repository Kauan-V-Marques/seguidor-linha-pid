#include "Tuning.h"

#include <math.h>

PidGains zieglerNichols(float ku, float tu, ZnRule rule) {
    PidGains g = {0.0f, 0.0f, 0.0f};
    if (!(isfinite(ku) && isfinite(tu) && ku > 0.0f && tu > 0.0f)) return g;

    float kp = 0.0f, ti = 0.0f, td = 0.0f;  // ti = 0 means "no integral"
    switch (rule) {
        case ZnRule::P: kp = 0.5f * ku; break;
        case ZnRule::PI: kp = 0.45f * ku; ti = tu / 1.2f; break;
        case ZnRule::PD: kp = 0.8f * ku; td = tu / 8.0f; break;
        case ZnRule::ClassicPID: kp = 0.6f * ku; ti = tu / 2.0f; td = tu / 8.0f; break;
        case ZnRule::SomeOvershoot: kp = ku / 3.0f; ti = tu / 2.0f; td = tu / 3.0f; break;
        case ZnRule::NoOvershoot: kp = 0.2f * ku; ti = tu / 2.0f; td = tu / 3.0f; break;
    }
    g.kp = kp;
    g.ki = ti > 0.0f ? kp / ti : 0.0f;
    g.kd = kp * td;
    return g;
}

const char* znRuleName(ZnRule rule) {
    switch (rule) {
        case ZnRule::P: return "P";
        case ZnRule::PI: return "PI";
        case ZnRule::PD: return "PD";
        case ZnRule::ClassicPID: return "classic PID";
        case ZnRule::SomeOvershoot: return "some overshoot";
        case ZnRule::NoOvershoot: return "no overshoot";
    }
    return "?";
}

TwiddleResult twiddle(CostFunction cost, void* context, float* params, const float* steps, uint8_t count,
                      const TwiddleOptions& options) {
    TwiddleResult result = {0.0f, 0, 0, false};
    if (count > TWIDDLE_MAX_PARAMS) count = TWIDDLE_MAX_PARAMS;

    float dp[TWIDDLE_MAX_PARAMS];
    for (uint8_t i = 0; i < count; i++) dp[i] = fabsf(steps[i]);

    auto evaluate = [&]() {
        result.evaluations++;
        const float c = cost(params, context);
        return isfinite(c) ? c : INFINITY;
    };
    auto clampParam = [&](uint8_t i) {
        if (options.nonNegative && params[i] < 0.0f) params[i] = 0.0f;
    };

    float best = evaluate();
    while (result.iterations < options.maxIterations) {
        float total = 0.0f;
        for (uint8_t i = 0; i < count; i++) total += dp[i];
        if (total < options.tolerance) {
            result.converged = true;
            break;
        }
        result.iterations++;

        for (uint8_t i = 0; i < count; i++) {
            if (dp[i] == 0.0f) continue;
            const float original = params[i];

            params[i] = original + dp[i];
            clampParam(i);
            float c = evaluate();
            if (c < best) {
                best = c;
                dp[i] *= 1.1f;
                continue;
            }

            params[i] = original - dp[i];
            clampParam(i);
            c = params[i] != original ? evaluate() : INFINITY;
            if (c < best) {
                best = c;
                dp[i] *= 1.1f;
                continue;
            }

            params[i] = original;
            dp[i] *= 0.9f;
        }
    }
    result.bestCost = best;
    return result;
}
