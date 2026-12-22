#pragma once

// Controlador PID com:
//  - anti-windup: o termo integral nunca passa dos limites da saída
//  - filtro passa-baixa no termo derivativo (reduz o ruído dos sensores)
//  - saída limitada a [outMin, outMax]
//  - parâmetros saneados: limites invertidos são trocados, o filtro fica em [0, 0.99],
//    ganhos NaN/infinitos viram 0 e limites NaN viram 0
//  - entradas NaN/infinitas são ignoradas, sem corromper o estado interno
class Pid {
public:
    Pid(float kp, float ki, float kd, float outMin, float outMax, float derivativeFilter = 0.0f);

    void setGains(float kp, float ki, float kd);
    void reset();

    // error: erro atual; dtSeconds: tempo desde a última chamada. Retorna a correção.
    float update(float error, float dtSeconds);

    float integral() const { return integral_; }
    float derivative() const { return derivative_; }

private:
    float clamp(float value) const;

    float kp_, ki_, kd_;
    float filter_;
    float outMin_ = 0.0f, outMax_ = 0.0f;  // 0 = sem filtro; perto de 1 = filtra muito
    float integral_ = 0.0f;
    float derivative_ = 0.0f;
    float previousError_ = 0.0f;
    bool hasPrevious_ = false;
};
