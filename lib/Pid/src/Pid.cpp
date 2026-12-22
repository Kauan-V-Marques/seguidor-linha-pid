#include "Pid.h"

#include <math.h>

namespace {
// A filter coefficient outside [0, 1) makes the derivative diverge or never react
float sanitizeFilter(float value) {
    if (!(value >= 0.0f)) return 0.0f;  // also catches NaN
    if (value > 0.99f) return 0.99f;
    return value;
}

// A NaN/infinite gain would turn every output into NaN; fall back to "term disabled"
float sanitizeGain(float value) {
    return isfinite(value) ? value : 0.0f;
}

// NaN limits would make clamp() a no-op, so the output would be unbounded
float sanitizeLimit(float value, float fallback) {
    return isnan(value) ? fallback : value;
}

// Non-negative finite value or 0 (used for time constants, rates and tracking gains)
float sanitizeNonNegative(float value) {
    return (isfinite(value) && value > 0.0f) ? value : 0.0f;
}
}  // namespace

Pid::Pid(float kp, float ki, float kd, float outMin, float outMax, float derivativeFilter)
    : kp_(sanitizeGain(kp)),
      ki_(sanitizeGain(ki)),
      kd_(sanitizeGain(kd)),
      filter_(sanitizeFilter(derivativeFilter)) {
    outMin = sanitizeLimit(outMin, 0.0f);
    outMax = sanitizeLimit(outMax, 0.0f);
    outMin_ = outMin < outMax ? outMin : outMax;
    outMax_ = outMin < outMax ? outMax : outMin;
    setIntegralLimit(-1.0f);
}

void Pid::setGains(float kp, float ki, float kd) {
    kp_ = sanitizeGain(kp);
    ki_ = sanitizeGain(ki);
    kd_ = sanitizeGain(kd);
}

void Pid::setAntiWindup(AntiWindup mode, float trackingGain) {
    antiWindup_ = mode;
    trackingGain_ = sanitizeNonNegative(trackingGain);
}

void Pid::setIntegralLimit(float limit) {
    if (isfinite(limit) && limit >= 0.0f) {
        integralMin_ = -limit;
        integralMax_ = limit;
    } else {
        integralMin_ = outMin_;
        integralMax_ = outMax_;
    }
    integral_ = clampIntegral(integral_);
}

void Pid::setDerivativeTimeConstant(float tauSeconds) {
    tau_ = sanitizeNonNegative(tauSeconds);
}

void Pid::setOutputRateLimit(float unitsPerSecond) {
    rateLimit_ = sanitizeNonNegative(unitsPerSecond);
}

void Pid::reset() {
    integral_ = 0.0f;
    derivative_ = 0.0f;
    previousError_ = 0.0f;
    previousOutput_ = 0.0f;
    hasPrevious_ = false;
    hasOutput_ = false;
    terms_ = PidTerms{0.0f, 0.0f, 0.0f, 0.0f, false};
}

float Pid::clamp(float value) const {
    if (value > outMax_) return outMax_;
    if (value < outMin_) return outMin_;
    return value;
}

float Pid::clampIntegral(float value) const {
    if (value > integralMax_) return integralMax_;
    if (value < integralMin_) return integralMin_;
    return value;
}

float Pid::limitRate(float value, float dtSeconds) const {
    if (rateLimit_ <= 0.0f || !hasOutput_ || dtSeconds <= 0.0f) return value;
    const float maxStep = rateLimit_ * dtSeconds;
    if (value > previousOutput_ + maxStep) return previousOutput_ + maxStep;
    if (value < previousOutput_ - maxStep) return previousOutput_ - maxStep;
    return value;
}

float Pid::update(float error, float dtSeconds) {
    if (!isfinite(error) || !isfinite(dtSeconds)) {
        // Uma leitura NaN/infinita contaminaria o integral e a derivada para sempre.
        // Ignora a amostra e mantém a última correção válida (sem P, que dependeria do erro).
        const float held = clamp(integral_ + derivative_);
        terms_ = PidTerms{0.0f, integral_, derivative_, held, false};
        return held;
    }

    const float proportional = kp_ * error;

    if (dtSeconds <= 0.0f) {
        // Sem passagem de tempo não há como integrar nem derivar
        const float out = clamp(proportional + integral_);
        terms_ = PidTerms{proportional, integral_, 0.0f, out, out != proportional + integral_};
        return out;
    }

    if (hasPrevious_) {
        const float raw = kd_ * (error - previousError_) / dtSeconds;
        const float alpha = tau_ > 0.0f ? tau_ / (tau_ + dtSeconds) : filter_;
        derivative_ = alpha * derivative_ + (1.0f - alpha) * raw;
    }
    previousError_ = error;
    hasPrevious_ = true;

    const float candidate = integral_ + ki_ * error * dtSeconds;
    const float unsaturated = proportional + candidate + derivative_;

    switch (antiWindup_) {
        case AntiWindup::Clamp:
            // O acumulado fica preso nos limites. Depois de um longo período saturado,
            // o controle responde logo quando o erro muda de lado.
            integral_ = clampIntegral(candidate);
            break;
        case AntiWindup::Conditional: {
            // Só integra se isso não empurrar a saída ainda mais para dentro da saturação
            const bool pushingUp = unsaturated > outMax_ && error > 0.0f;
            const bool pushingDown = unsaturated < outMin_ && error < 0.0f;
            if (!pushingUp && !pushingDown) integral_ = clampIntegral(candidate);
            break;
        }
        case AntiWindup::BackCalculation: {
            const float excess = clamp(unsaturated) - unsaturated;  // 0 when not saturated
            integral_ = clampIntegral(candidate + trackingGain_ * excess * dtSeconds);
            break;
        }
    }

    const float sum = proportional + integral_ + derivative_;
    const float out = limitRate(clamp(sum), dtSeconds);
    previousOutput_ = out;
    hasOutput_ = true;
    terms_ = PidTerms{proportional, integral_, derivative_, out, sum > outMax_ || sum < outMin_};
    return out;
}
