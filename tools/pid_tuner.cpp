// pid_tuner: host command-line tool around the simulation in lib/Simulation.
//
//   pid_tuner simulate  [gains] [--scenario NAME] [--csv FILE]   run scenarios, export telemetry
//   pid_tuner benchmark [--kp A:B:STEP] [--kd A:B:STEP] [--csv FILE]   grid search of gains
//   pid_tuner twiddle   [gains] [--with-ki]                      auto-tune by coordinate descent
//   pid_tuner zn        [--relay PWM]                            relay test + Ziegler-Nichols rules
//   pid_tuner speed     [gains]                                  max base speed that keeps the line
//   pid_tuner windup    [--csv FILE]                             compare anti-windup strategies
//
// Gains: --kp X --ki X --kd X --filter X --tau S --speed PWM --noise ADC
//        --anti-windup clamp|conditional|back --tracking K
// Defaults come from include/tuning.h. Tables are printed as Markdown.

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "Simulation.h"
#include "Tuning.h"
#include "tuning.h"

namespace {

const uint8_t MAX_SCENARIOS = 8;

// Real robots have noisy sensors and some actuation delay; tuning on an ideal model
// rewards absurdly high gains that would oscillate on a track.
RobotModel realisticModel() {
    RobotModel m;
    m.sensorNoise = 20.0f;
    m.actuationDelay = 0.012f;  // 4 ms loop + PWM/driver response
    return m;
}

struct Options {
    ControllerConfig controller = ControllerConfig::shipped();
    RobotModel model = realisticModel();
    const char* scenario = "all";
    const char* csv = nullptr;
    float kpFrom = 40.0f, kpTo = 400.0f, kpStep = 20.0f;
    float kdFrom = 0.0f, kdTo = 20.0f, kdStep = 2.0f;
    float relay = 60.0f;
    bool withKi = false;
};

[[noreturn]] void usage(const char* message) {
    if (message) fprintf(stderr, "error: %s\n\n", message);
    fprintf(stderr,
            "usage: pid_tuner simulate|benchmark|twiddle|zn|speed|windup [options]\n"
            "  --kp X --ki X --kd X       controller gains (default: include/tuning.h)\n"
            "  --filter X | --tau S       derivative filter coefficient or time constant\n"
            "  --anti-windup MODE         clamp, conditional (default) or back\n"
            "  --tracking K               back-calculation tracking gain (1/s)\n"
            "  --speed PWM                base speed\n"
            "  --noise ADC                sensor noise standard deviation (default 20 ADC counts)\n"
            "  --delay S                  actuation delay in seconds (default 0.012)\n"
            "  --scenario NAME            one scenario of the suite (simulate), default all\n"
            "  --csv FILE                 write telemetry / benchmark rows as CSV\n"
            "  --kp A:B:STEP --kd A:B:STEP   grid for benchmark\n"
            "  --relay PWM                relay amplitude for zn (default 60)\n"
            "  --with-ki                  twiddle also tunes KI\n");
    exit(2);
}

float parseFloat(const char* text, const char* name) {
    char* end = nullptr;
    const float value = strtof(text, &end);
    if (end == text || *end != '\0' || !isfinite(value)) {
        fprintf(stderr, "error: invalid number for %s: '%s'\n", name, text);
        exit(2);
    }
    return value;
}

void parseRange(const char* text, float* from, float* to, float* step, const char* name) {
    char buf[64];
    strncpy(buf, text, sizeof buf - 1);
    buf[sizeof buf - 1] = '\0';
    char* a = strtok(buf, ":");
    char* b = strtok(nullptr, ":");
    char* c = strtok(nullptr, ":");
    if (!a || !b || !c) usage("ranges are written as FROM:TO:STEP");
    *from = parseFloat(a, name);
    *to = parseFloat(b, name);
    *step = parseFloat(c, name);
    if (*step <= 0.0f || *to < *from) usage("range needs STEP > 0 and TO >= FROM");
}

Options parse(int argc, char** argv) {
    Options o;
    for (int i = 2; i < argc; i++) {
        const char* a = argv[i];
        auto next = [&]() -> const char* {
            if (i + 1 >= argc) usage("missing value");
            return argv[++i];
        };
        if (!strcmp(a, "--kp")) {
            const char* v = next();
            if (strchr(v, ':')) parseRange(v, &o.kpFrom, &o.kpTo, &o.kpStep, a);
            else o.controller.kp = parseFloat(v, a);
        } else if (!strcmp(a, "--kd")) {
            const char* v = next();
            if (strchr(v, ':')) parseRange(v, &o.kdFrom, &o.kdTo, &o.kdStep, a);
            else o.controller.kd = parseFloat(v, a);
        } else if (!strcmp(a, "--ki")) o.controller.ki = parseFloat(next(), a);
        else if (!strcmp(a, "--filter")) o.controller.derivativeFilter = parseFloat(next(), a);
        else if (!strcmp(a, "--tau")) o.controller.derivativeTau = parseFloat(next(), a);
        else if (!strcmp(a, "--tracking")) o.controller.trackingGain = parseFloat(next(), a);
        else if (!strcmp(a, "--speed")) o.controller.baseSpeed = static_cast<int16_t>(parseFloat(next(), a));
        else if (!strcmp(a, "--noise")) o.model.sensorNoise = parseFloat(next(), a);
        else if (!strcmp(a, "--delay")) o.model.actuationDelay = parseFloat(next(), a);
        else if (!strcmp(a, "--relay")) o.relay = parseFloat(next(), a);
        else if (!strcmp(a, "--scenario")) o.scenario = next();
        else if (!strcmp(a, "--csv")) o.csv = next();
        else if (!strcmp(a, "--with-ki")) o.withKi = true;
        else if (!strcmp(a, "--anti-windup")) {
            const char* v = next();
            if (!strcmp(v, "clamp")) o.controller.antiWindup = AntiWindup::Clamp;
            else if (!strcmp(v, "conditional")) o.controller.antiWindup = AntiWindup::Conditional;
            else if (!strcmp(v, "back")) o.controller.antiWindup = AntiWindup::BackCalculation;
            else usage("anti-windup must be clamp, conditional or back");
        } else {
            fprintf(stderr, "error: unknown option '%s'\n", a);
            usage(nullptr);
        }
    }
    if (o.controller.baseSpeed <= 0 || o.controller.baseSpeed > o.controller.maxSpeed)
        usage("--speed must be in 1..MAX_SPEED");
    return o;
}

FILE* openCsv(const char* path) {
    if (path == nullptr) return nullptr;
    FILE* f = fopen(path, "w");
    if (f == nullptr) {
        fprintf(stderr, "error: cannot write '%s'\n", path);
        exit(1);
    }
    return f;
}

// ---------------------------------------------------------------- telemetry CSV

struct CsvSink {
    FILE* file;
    const char* run;
};

void writeHeader(FILE* f) {
    fprintf(f, "run,t_s,distance_m,offset_mm,heading_deg,curvature,error,line_found,p,i,d,correction,left,right\n");
}

void writeSample(const TelemetrySample& s, void* context) {
    const CsvSink* sink = static_cast<const CsvSink*>(context);
    fprintf(sink->file, "%s,%.3f,%.4f,%.3f,%.3f,%.3f,%.4f,%d,%.2f,%.2f,%.2f,%.2f,%d,%d\n", sink->run, s.t,
            s.distance, s.offset * 1000.0f, s.headingDeg, s.curvature, s.error, s.lineFound ? 1 : 0, s.p, s.i,
            s.d, s.correction, s.leftPwm, s.rightPwm);
}

// ---------------------------------------------------------------- commands

void printMetricsHeader() {
    printf("| scenario | done | lap s | RMS error | max offset mm | settle s | overshoot mm | lost s | slew PWM |\n");
    printf("|---|---|---|---|---|---|---|---|---|\n");
}

void printMetrics(const char* name, const SimMetrics& m) {
    char settle[16];
    if (m.settlingTime >= 0.0f) snprintf(settle, sizeof settle, "%.2f", m.settlingTime);
    else snprintf(settle, sizeof settle, "-");
    printf("| %s | %s | %.2f | %.3f | %.1f | %s | %.1f | %.3f | %.2f |\n", name, m.completed ? "yes" : "no",
           m.lapTime, m.rmsError, m.maxOffset * 1000.0f, settle, m.overshoot * 1000.0f, m.timeLost, m.meanSlew);
}

void printGains(const char* label, const ControllerConfig& c) {
    printf("%s: KP=%.2f KI=%.2f KD=%.3f, base speed %d, loop %.0f Hz\n", label, c.kp, c.ki, c.kd, c.baseSpeed,
           1.0f / c.loopPeriod);
}

int cmdSimulate(const Options& o) {
    Scenario suite[MAX_SCENARIOS];
    const uint8_t n = standardScenarios(suite, MAX_SCENARIOS);
    FILE* csv = openCsv(o.csv);
    if (csv) writeHeader(csv);

    printGains("Controller", o.controller);
    printf("\n");
    printMetricsHeader();
    float total = 0.0f;
    bool any = false;
    for (uint8_t i = 0; i < n; i++) {
        if (strcmp(o.scenario, "all") != 0 && strcmp(o.scenario, suite[i].name) != 0) continue;
        any = true;
        CsvSink sink = {csv, suite[i].name};
        const SimMetrics m = simulate(o.model, o.controller, suite[i], csv ? writeSample : nullptr, &sink);
        printMetrics(suite[i].name, m);
        total += tuningCost(m, o.controller.maxSpeed);
    }
    if (csv) fclose(csv);
    if (!any) {
        fprintf(stderr, "error: unknown scenario '%s'; available:", o.scenario);
        for (uint8_t i = 0; i < n; i++) fprintf(stderr, " %s", suite[i].name);
        fprintf(stderr, "\n");
        return 2;
    }
    printf("\nTuning cost (lower is better): %.4f\n", total);
    return 0;
}

int cmdBenchmark(const Options& o) {
    Scenario suite[MAX_SCENARIOS];
    const uint8_t n = standardScenarios(suite, MAX_SCENARIOS);
    FILE* csv = openCsv(o.csv);
    if (csv) fprintf(csv, "kp,kd,cost,rms_error,max_offset_mm,time_lost_s,mean_slew,completed\n");

    struct Row { float kp, kd, cost; };
    Row best[5];
    uint8_t kept = 0;
    uint32_t evaluated = 0;

    for (float kp = o.kpFrom; kp <= o.kpTo + 1e-3f; kp += o.kpStep) {
        for (float kd = o.kdFrom; kd <= o.kdTo + 1e-3f; kd += o.kdStep) {
            ControllerConfig c = o.controller;
            c.kp = kp;
            c.kd = kd;
            float cost = 0.0f, rms = 0.0f, maxOffset = 0.0f, lost = 0.0f, slew = 0.0f;
            uint8_t completed = 0;
            for (uint8_t i = 0; i < n; i++) {
                const SimMetrics m = simulate(o.model, c, suite[i]);
                cost += tuningCost(m, c.maxSpeed);
                rms += m.rmsError / n;
                maxOffset = fmaxf(maxOffset, m.maxOffset);
                lost += m.timeLost;
                slew += m.meanSlew / n;
                completed = static_cast<uint8_t>(completed + (m.completed ? 1 : 0));
            }
            evaluated++;
            if (csv)
                fprintf(csv, "%.2f,%.3f,%.5f,%.5f,%.2f,%.3f,%.3f,%u\n", kp, kd, cost, rms, maxOffset * 1000.0f,
                        lost, slew, completed);

            // keep the 5 best, sorted
            Row row = {kp, kd, cost};
            for (uint8_t k = 0; k < 5; k++) {
                if (k >= kept || row.cost < best[k].cost) {
                    for (uint8_t m = (kept < 5 ? kept : 4); m > k; m--) best[m] = best[m - 1];
                    best[k] = row;
                    if (kept < 5) kept++;
                    break;
                }
            }
        }
    }
    if (csv) fclose(csv);

    const float shipped = suiteCost(o.model, o.controller, suite, n);
    printf("Evaluated %u gain pairs on %u scenarios (speed %d, noise %.0f ADC).\n\n", evaluated, n,
           o.controller.baseSpeed, o.model.sensorNoise);
    printf("| rank | KP | KD | cost |\n|---|---|---|---|\n");
    for (uint8_t k = 0; k < kept; k++) printf("| %u | %.1f | %.2f | %.4f |\n", k + 1, best[k].kp, best[k].kd, best[k].cost);
    printf("| tuning.h | %.1f | %.2f | %.4f |\n", o.controller.kp, o.controller.kd, shipped);
    return 0;
}

struct TwiddleContext {
    const Options* options;
    Scenario suite[MAX_SCENARIOS];
    uint8_t count;
};

// Parameters are scaled so a step of 1 means a similar change for every gain
const float KP_SCALE = 100.0f, KD_SCALE = 10.0f, KI_SCALE = 100.0f;

float twiddleCost(const float* p, void* context) {
    const TwiddleContext* ctx = static_cast<const TwiddleContext*>(context);
    ControllerConfig c = ctx->options->controller;
    c.kp = p[0] * KP_SCALE;
    c.kd = p[1] * KD_SCALE;
    c.ki = p[2] * KI_SCALE;
    return suiteCost(ctx->options->model, c, ctx->suite, ctx->count);
}

int cmdTwiddle(const Options& o) {
    TwiddleContext ctx;
    ctx.options = &o;
    ctx.count = standardScenarios(ctx.suite, MAX_SCENARIOS);

    float params[3] = {o.controller.kp / KP_SCALE, o.controller.kd / KD_SCALE, o.controller.ki / KI_SCALE};
    const float steps[3] = {0.4f, 0.4f, o.withKi ? 0.2f : 0.0f};
    const float before = twiddleCost(params, &ctx);
    TwiddleOptions options;
    options.tolerance = 0.005f;
    options.maxIterations = 150;
    const TwiddleResult r = twiddle(twiddleCost, &ctx, params, steps, 3, options);

    printGains("Start", o.controller);
    printf("Start cost: %.4f\n", before);
    printf("Twiddle: %u passes, %lu simulations, %s, best cost %.4f (%.1f%% better)\n\n", r.iterations,
           static_cast<unsigned long>(r.evaluations * ctx.count), r.converged ? "converged" : "iteration limit",
           r.bestCost, before > 0.0f ? 100.0f * (before - r.bestCost) / before : 0.0f);
    printf("Suggested include/tuning.h values:\n\n");
    printf("constexpr float KP = %.1ff;\nconstexpr float KI = %.2ff;\nconstexpr float KD = %.2ff;\n",
           params[0] * KP_SCALE, params[2] * KI_SCALE, params[1] * KD_SCALE);
    return 0;
}

int cmdZn(const Options& o) {
    Scenario suite[MAX_SCENARIOS];
    const uint8_t n = standardScenarios(suite, MAX_SCENARIOS);
    const RelayResult relay = relayExperiment(o.model, o.controller, o.relay);
    if (!relay.oscillated) {
        printf("The relay experiment did not produce a stable oscillation (try a smaller --relay).\n");
        return 1;
    }
    printf("Relay experiment (h = %.0f PWM): amplitude a = %.3f, Tu = %.3f s, Ku = 4h/(pi a) = %.1f\n\n",
           o.relay, relay.amplitude, relay.period, relay.ultimateGain);
    printf("| rule | KP | KI | KD | suite cost |\n|---|---|---|---|---|\n");
    const ZnRule rules[] = {ZnRule::P, ZnRule::PD, ZnRule::PI, ZnRule::ClassicPID, ZnRule::SomeOvershoot,
                            ZnRule::NoOvershoot};
    for (ZnRule rule : rules) {
        const PidGains g = zieglerNichols(relay.ultimateGain, relay.period, rule);
        ControllerConfig c = o.controller;
        c.kp = g.kp;
        c.ki = g.ki;
        c.kd = g.kd;
        printf("| %s | %.1f | %.1f | %.2f | %.4f |\n", znRuleName(rule), g.kp, g.ki, g.kd, suiteCost(o.model, c, suite, n));
    }
    printf("| tuning.h | %.1f | %.1f | %.2f | %.4f |\n", o.controller.kp, o.controller.ki, o.controller.kd,
           suiteCost(o.model, o.controller, suite, n));
    return 0;
}

int cmdSpeed(const Options& o) {
    Scenario suite[MAX_SCENARIOS];
    const uint8_t n = standardScenarios(suite, MAX_SCENARIOS);
    printGains("Controller", o.controller);
    const int16_t safe = maxSafeSpeed(o.model, o.controller, suite, n);
    printf("Max base speed that never loses the line on the suite: %d PWM (%.2f m/s)\n", safe,
           safe * o.model.speedAtFullPwm / 255.0f);
    return 0;
}

int cmdWindup(const Options& o) {
    // A sharp 90 degree corner: the line leaves the sensor bar, the error saturates at the
    // side it was last seen and the output saturates while the robot turns back to it.
    static const TrackSegment segments[] = {{0.4f, 0.0f}, {0.5f * 3.14159265f * 0.04f, 1.0f / 0.04f}, {1.2f, 0.0f}};
    const Scenario scenario = {"windup", 0.0f, 0.0f, Track{segments, 3}, 15.0f};
    struct Mode { const char* name; AntiWindup mode; float tracking; };
    const Mode modes[] = {{"clamp", AntiWindup::Clamp, 0.0f},
                          {"conditional", AntiWindup::Conditional, 0.0f},
                          {"back_calculation", AntiWindup::BackCalculation, 100.0f}};
    FILE* csv = openCsv(o.csv);
    if (csv) writeHeader(csv);

    printf("High-KI run (KP=%.0f KI=1500 KD=%.1f, speed 150) through a sharp 90 degree corner (R = 4 cm):\n\n",
           o.controller.kp, o.controller.kd);
    printMetricsHeader();
    for (const Mode& m : modes) {
        ControllerConfig c = o.controller;
        c.ki = 1500.0f;
        c.baseSpeed = 150;
        c.antiWindup = m.mode;
        c.trackingGain = m.tracking;
        CsvSink sink = {csv, m.name};
        printMetrics(m.name, simulate(o.model, c, scenario, csv ? writeSample : nullptr, &sink));
    }
    if (csv) fclose(csv);
    return 0;
}

}  // namespace

int main(int argc, char** argv) {
    if (argc < 2) usage(nullptr);
    const char* command = argv[1];
    if (!strcmp(command, "-h") || !strcmp(command, "--help")) usage(nullptr);
    const Options o = parse(argc, argv);

    if (!strcmp(command, "simulate")) return cmdSimulate(o);
    if (!strcmp(command, "benchmark")) return cmdBenchmark(o);
    if (!strcmp(command, "twiddle")) return cmdTwiddle(o);
    if (!strcmp(command, "zn")) return cmdZn(o);
    if (!strcmp(command, "speed")) return cmdSpeed(o);
    if (!strcmp(command, "windup")) return cmdWindup(o);
    usage("unknown command");
}
