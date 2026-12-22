#pragma once

#include <stdint.h>

// How the integral term is kept from winding up while the output is saturated.
enum class AntiWindup : uint8_t {
    // The integral itself is clamped to the integral limits (default: the output limits).
    Clamp,
    // Conditional integration: the integral stops growing while the output is saturated
    // and the error would push it further into saturation.
    Conditional,
    // Back-calculation: the difference between the saturated and the unsaturated output
    // is fed back into the integral with a tracking gain (1/s), bleeding it off smoothly.
    BackCalculation,
};

// Individual terms of the last update, for telemetry and tuning.
struct PidTerms {
    float proportional;
    float integral;
    float derivative;
    float output;    // after clamping and rate limiting
    bool saturated;  // the unclamped sum was outside the output limits
};

// Controlador PID com:
//  - anti-windup configurável (Clamp, Conditional, BackCalculation)
//  - filtro passa-baixa no termo derivativo, por coeficiente fixo ou por constante de
//    tempo (independe do dt, que varia com o jitter do millis())
//  - saída limitada a [outMin, outMax] e, opcionalmente, taxa máxima de variação
//  - parâmetros saneados: limites invertidos são trocados, o filtro fica em [0, 0.99],
//    ganhos NaN/infinitos viram 0 e limites NaN viram 0
//  - entradas NaN/infinitas são ignoradas, sem corromper o estado interno
class Pid {
public:
    Pid(float kp, float ki, float kd, float outMin, float outMax, float derivativeFilter = 0.0f);

    void setGains(float kp, float ki, float kd);
    float kp() const { return kp_; }
    float ki() const { return ki_; }
    float kd() const { return kd_; }

    // trackingGain is only used by BackCalculation (typical: 1 / integral time). Non-finite
    // or negative values become 0, which disables the feedback.
    void setAntiWindup(AntiWindup mode, float trackingGain = 0.0f);
    AntiWindup antiWindup() const { return antiWindup_; }

    // Symmetric bound for the integral term (|integral| <= limit). A non-finite or
    // negative value restores the default (the output limits).
    void setIntegralLimit(float limit);

    // Derivative low-pass filter as a time constant in seconds: alpha = tau / (tau + dt)
    // is recomputed every update, so the cut-off frequency does not depend on the loop
    // timing. 0 (or invalid) goes back to the fixed coefficient from the constructor.
    void setDerivativeTimeConstant(float tauSeconds);

    // Maximum output change per second (e.g. to protect gearboxes). 0 = unlimited.
    void setOutputRateLimit(float unitsPerSecond);

    void reset();

    // error: erro atual; dtSeconds: tempo desde a última chamada. Retorna a correção.
    float update(float error, float dtSeconds);

    float integral() const { return integral_; }
    float derivative() const { return derivative_; }
    const PidTerms& lastTerms() const { return terms_; }

private:
    float clamp(float value) const;
    float clampIntegral(float value) const;
    float limitRate(float value, float dtSeconds) const;

    float kp_, ki_, kd_;
    float filter_;                        // 0 = sem filtro; perto de 1 = filtra muito
    float tau_ = 0.0f;                    // > 0: filtro por constante de tempo
    float outMin_ = 0.0f, outMax_ = 0.0f;
    float integralMin_ = 0.0f, integralMax_ = 0.0f;
    float rateLimit_ = 0.0f;
    AntiWindup antiWindup_ = AntiWindup::Clamp;
    float trackingGain_ = 0.0f;

    float integral_ = 0.0f;
    float derivative_ = 0.0f;
    float previousError_ = 0.0f;
    float previousOutput_ = 0.0f;
    bool hasPrevious_ = false;
    bool hasOutput_ = false;
    PidTerms terms_ = {0.0f, 0.0f, 0.0f, 0.0f, false};
};
