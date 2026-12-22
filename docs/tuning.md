# Tuning the PID in simulation

Tuning on the track is slow: every change means flashing, placing the robot and watching it for a few seconds. This project moves most of that work to the PC. `lib/Simulation` runs the **real** `LineSensor`, `Pid` and `mixDrive` code against a model of the robot, and `tools/pid_tuner` uses it to benchmark gains, auto-tune them and export telemetry that `tools/plot_telemetry.py` turns into the plots below.

> All numbers on this page come from the simulator (`tools/make_docs_plots.sh` regenerates the plots). They are a starting point and a regression check, not a replacement for a test on the real track.

## The model

| Part | What is modelled |
| --- | --- |
| Sensor bar | 6 reflectance sensors, 9.525 mm pitch, 6 mm aperture each, over 19 mm tape; raw ADC values 100 (floor) to 900 (tape) |
| Noise | Gaussian noise on every ADC reading (default for tuning: σ = 20 counts), deterministic per seed |
| Actuation delay | FIFO of motor commands (default for tuning: 12 ms = loop period + PWM/driver response) |
| Motors | first-order lag (τ = 50 ms), 0.6 m/s at PWM 255 |
| Kinematics | differential drive, 12 cm wheelbase, sensor bar 6 cm ahead of the axle, path-relative (Frenet) coordinates on tracks made of constant-curvature segments |

The calibration is the same sweep the firmware does while spinning in place, and the controller runs at the firmware's 250 Hz with the values from `include/tuning.h`.

### Scenario suite

| Scenario | Track | Start |
| --- | --- | --- |
| `offset_15mm` | 1 m straight | 15 mm to the right of the line |
| `heading_-20deg` | 1 m straight | pointing 20° to the left |
| `curve_right_r0.3` / `curve_left_r0.3` | 0.5 m straight + 3/4 circle, R = 0.3 m | centred |
| `s_curve_r0.25` | alternating R = 0.25 m arcs | centred |
| `competition_lap` | ~7.6 m: straights, R = 0.3 m and R = 0.2 m curves, a chicane | 5 mm / 5° off |

Each run reports lap time, RMS sensor error, max offset, settling time (offset below 2 mm for good), overshoot, time with the line lost and the mean output change per step ("slew", which grows when noise is amplified). The **tuning cost** used by the auto-tuners is `RMS error + 2 × slew/255 + 2 × seconds lost + 1 per unfinished track`, summed over the suite.

## Shipped gains

`pid_tuner simulate` (KP = 140, KD = 6, noise 20 ADC, 12 ms delay):

| scenario | done | lap s | RMS error | max offset mm | settle s | overshoot mm | lost s | slew PWM |
|---|---|---|---|---|---|---|---|---|
| offset_15mm | yes | 2.85 | 0.106 | 15.0 | 0.32 | 1.9 | 0.000 | 7.35 |
| heading_-20deg | yes | 2.86 | 0.178 | 10.2 | 0.37 | 2.0 | 0.000 | 7.74 |
| curve_right_r0.3 | yes | 5.43 | 0.183 | 2.3 | 1.52 | 0.0 | 0.000 | 11.94 |
| curve_left_r0.3 | yes | 5.43 | 0.184 | 1.9 | 0.00 | 0.0 | 0.000 | 11.75 |
| s_curve_r0.25 | yes | 8.38 | 0.228 | 3.0 | 1.04 | 0.0 | 0.000 | 13.17 |
| competition_lap | yes | 20.49 | 0.164 | 7.0 | 12.77 | 2.5 | 0.000 | 10.34 |

Tuning cost: **1.53**. The robot never loses the line, and `pid_tuner speed` finds that these gains stay on the suite up to a base speed of 250 PWM (0.59 m/s).

![Competition lap with the shipped gains](img/competition_lap.png)

## Benchmark of gains

`pid_tuner benchmark` sweeps KP from 40 to 400 and KD from 0 to 20 (209 pairs × 6 scenarios) and `tools/plot_benchmark.py` draws the cost:

![Gain benchmark heatmap](img/benchmark.png)

Two things stand out:

- **Low KP (left)** is the expensive region: the robot is sluggish, cuts the curves and on the tighter ones leaves the tape.
- **High KD (top)** costs more and more because the derivative of a noisy sensor is mostly noise: the output chatters, which shows up as slew. This is what `DERIVATIVE_FILTER` (and the new time-constant filter) is for.

## Auto-tuning

### Twiddle (coordinate descent)

`pid_tuner twiddle` starts from `tuning.h` and nudges each gain up and down, growing the step after an improvement and shrinking it otherwise (`lib/Tuning`). It needs no gradient, which suits a cost measured by running six simulations:

```text
Start cost: 1.5317
Twiddle: 72 passes, 1554 simulations, converged, best cost 0.8618 (43.7% better)

constexpr float KP = 320.7f;
constexpr float KI = 0.00f;
constexpr float KD = 0.74f;
```

It agrees with the benchmark: in this model a higher KP with little KD wins. The plot shows the trade-off: the tuned gains pull the robot back to the line in about half the time, at the price of a small overshoot and a slightly larger residual offset inside the sensor's dead band (the error is 0 while both central sensors see the tape).

![Step response: shipped vs auto-tuned](img/step_response.png)

### Relay experiment + Ziegler-Nichols

`pid_tuner zn` runs the Åström-Hägglund relay test: the PID is replaced by a ±60 PWM relay, the robot settles into a limit cycle, and its amplitude `a` and period `Tu` give the ultimate gain `Ku = 4h / (πa)`. The classic Ziegler-Nichols rules then turn `Ku` and `Tu` into gains:

```text
Relay experiment (h = 60 PWM): amplitude a = 0.400, Tu = 0.212 s, Ku = 4h/(pi a) = 191.0
```

| rule | KP | KI | KD | suite cost |
|---|---|---|---|---|
| P | 95.5 | 0.0 | 0.00 | 1.53 |
| PD | 152.8 | 0.0 | 4.05 | 1.32 |
| PI | 85.9 | 486.5 | 0.00 | 105.5 |
| classic PID | 114.6 | 1081.1 | 3.04 | 8.09 |
| some overshoot | 63.7 | 600.6 | 4.50 | 72.4 |
| no overshoot | 38.2 | 360.4 | 2.70 | 145.1 |
| tuning.h | 140.0 | 0.0 | 6.00 | 1.53 |

Lessons from this table:

- The **PD rule lands very close to the hand-tuned gains** (152.8 / 4.05 vs 140 / 6), a nice sanity check of both.
- Every rule **with an integral term is much worse**. A line follower has no steady-state error worth integrating on straights, and on curves the integral keeps building while the curvature changes, so KI = 0 in `tuning.h` is the right call.
- `Ku` depends on the relay amplitude (`--relay 20` gives a smaller `Ku`), because the sensor bar is not linear: its error is quantized by the sensor pitch and saturates at the edges. Ziegler-Nichols assumes a linear plant, so it is only a starting point here.

## Anti-windup

When the error saturates (the line leaves the sensor bar in a sharp corner), a large integral keeps growing even though the output cannot follow. `Pid` now supports three strategies, compared by `pid_tuner windup` with an intentionally large KI = 1500 through a 90° corner of 4 cm radius:

| strategy | lap s | RMS error | max offset mm | lost s |
|---|---|---|---|---|
| `Clamp` (integral limited to the output range, the old behaviour) | 9.99 | 0.880 | 70.4 | 6.36 |
| `Conditional` (stop integrating while saturated in the same direction) | 4.80 | 0.261 | 15.3 | 0.07 |
| `BackCalculation` (feed the saturation excess back, Kt = 100/s) | 5.44 | 0.639 | 38.2 | 0.63 |

![Anti-windup comparison](img/anti_windup.png)

With plain clamping the integral stays at the limit after the corner and the robot oscillates around the line, losing it for more than 6 s. Conditional integration recovers almost immediately, so the firmware now uses `AntiWindup::Conditional` (it changes nothing while `KI = 0`, but keeps the robot safe if someone adds integral action).

## Other controller improvements

- **Derivative filter by time constant** (`setDerivativeTimeConstant`): `alpha = τ / (τ + dt)` is recomputed every update, so the cut-off frequency no longer changes with the jitter of `millis()`. The fixed coefficient is still the default.
- **Integral limit** (`setIntegralLimit`) independent of the output limits.
- **Output rate limit** (`setOutputRateLimit`) to protect gearboxes from full-reverse steps.
- **`lastTerms()`** exposes P, I, D, output and a saturation flag; the firmware streams them over serial.

## Using real telemetry

The firmware prints `t_ms,estado,erro,correcao,p,i,d,esquerda,direita` every 50 ms. To compare a real run with the simulation:

```bash
pip install -r tools/requirements.txt
python tools/serial_logger.py --port /dev/ttyUSB0 --seconds 20 -o pista.csv
python tools/plot_telemetry.py pista.csv --summary -o pista.png
```

The same plotting script reads simulator CSVs (`pid_tuner simulate --csv sim.csv`), so real and simulated responses can be put side by side.

## Reproducing everything

```bash
tools/make_docs_plots.sh          # builds pid_tuner, runs every command, regenerates docs/img/*.png

cmake -S . -B build-release -DCMAKE_BUILD_TYPE=Release && cmake --build build-release --target pid_tuner
build-release/pid_tuner simulate --scenario competition_lap --csv lap.csv
build-release/pid_tuner benchmark --kp 100:300:20 --kd 0:10:1 --csv grid.csv
build-release/pid_tuner twiddle --with-ki
build-release/pid_tuner zn --relay 40
build-release/pid_tuner speed --kp 200 --kd 4
build-release/pid_tuner simulate --noise 0 --delay 0     # ideal model
```
