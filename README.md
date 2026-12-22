# PID Line Follower

![CI](https://github.com/Kauan-V-Marques/seguidor-linha-pid/actions/workflows/ci.yml/badge.svg)
![C++](https://img.shields.io/badge/C%2B%2B-17-00599C?logo=cplusplus&logoColor=white)
![PlatformIO](https://img.shields.io/badge/PlatformIO-Arduino%20%7C%20ESP32-F5822A?logo=platformio&logoColor=white)

Firmware for a **line-following robot** (*seguidor de linha*) on **Arduino Uno/Nano** and **ESP32**, written in C++ with PlatformIO. It uses a **PID controller**, an analog reflectance sensor bar and a state machine that calibrates, runs, searches for the line when it disappears and stops for safety.

All control logic is separated from the hardware and covered by **automated tests that run on a PC**, including a **closed-loop simulation** that drives a model of the robot with the real controller code and the shipped gains. On top of that simulation there is a **tuning toolkit**: a gain benchmark, **twiddle** and **relay + Ziegler-Nichols auto-tuners**, telemetry CSV export and Python plotting for both simulated and real runs. See **[docs/tuning.md](docs/tuning.md)** for the results and response plots.

![Step response: shipped vs auto-tuned gains](docs/img/step_response.png)

## Stack

| Area | Tooling |
| --- | --- |
| Firmware | C++ (Arduino framework), PlatformIO, Arduino Uno/Nano and ESP32 |
| Control | PID with selectable anti-windup (clamp, conditional, back-calculation), dt-independent derivative filter, rate limit; weighted-average line position |
| Simulation | Kinematic robot model with sensor geometry, noise, actuation delay and motor lag; track made of curvature segments |
| Tuning | C++ `pid_tuner` CLI (benchmark, twiddle, relay/Ziegler-Nichols, max speed, anti-windup study) |
| Telemetry | CSV over serial with P/I/D terms, `serial_logger.py`, `plot_telemetry.py`, `plot_benchmark.py` (matplotlib) |
| Tests | Unity (67 tests in 6 suites) via `pio test -e native` or CMake/CTest, plus tuner smoke tests and pytest for the Python tools |
| Quality | `-Werror`, AddressSanitizer + UBSan, compile-time checks on the tuning values |
| CI | GitHub Actions: native tests, sanitizer build, firmware build for both boards, tuning report with plots as artifacts |

## How it works

```mermaid
stateDiagram-v2
    [*] --> Calibrating
    Calibrating --> Ready: sensors calibrated (min. 2.5 s)
    Ready --> Running: button
    Running --> Searching: line lost for more than 120 ms
    Searching --> Running: line found
    Searching --> Stopped: 1.5 s without the line
    Running --> Stopped: button
    Searching --> Stopped: button
    Stopped --> Ready: button
```

1. **Calibration:** the robot spins in place, sweeping the sensors over line and floor, and stores each sensor's minimum and maximum
2. **Line reading:** values are normalized (0 = white, 1000 = black) and the position comes from a **weighted average** of the sensors, turned into an error from -1 (line on the left) to +1 (on the right)
3. **PID:** the correction is added to one wheel and subtracted from the other
4. **Line lost:** the error saturates on the side where the line was last seen and the robot turns that way. Short gaps (crossings, damaged tape) are tolerated

### Control loop

```mermaid
flowchart LR
    S[Sensor bar<br/>analogRead] --> N[LineSensor<br/>normalize + weighted position]
    N -->|"error in [-1, 1]"| P[Pid<br/>P + I anti-windup + filtered D]
    P -->|correction| M[mixDrive<br/>base ± correction, clamped]
    M -->|PWM left/right| H[TB6612FNG<br/>H-bridge]
    H --> R((Robot on track))
    R --> S
    SM[RobotStateMachine] -. enables / resets .-> P
```

### PID details

- **Anti-windup:** three strategies. `Clamp` limits the integral to the output range; `Conditional` (used by the firmware) stops integrating while the output is saturated in the direction of the error; `BackCalculation` bleeds the integral with a tracking gain. In simulation, conditional integration recovers from a sharp corner in 0.07 s where plain clamping loses the line for 6 s ([comparison](docs/tuning.md#anti-windup))
- **Filtered derivative:** a low-pass filter reduces sensor noise, either as a fixed coefficient or as a time constant recomputed from the real `dt` every loop
- **Integral and rate limits:** optional bound on the integral and on how fast the output may change
- **Telemetry hooks:** `lastTerms()` returns P, I, D, output and a saturation flag
- **Real dt:** the interval comes from `millis()`, and the code stays correct when `millis()` wraps around (about 49 days)
- **Defensive inputs:** NaN/infinite errors, gains or limits never corrupt the internal state; swapped limits are fixed; a NaN correction never reaches the motor cast

## Project structure

```text
lib/Pid/                 PID controller (plain C++)
lib/LineSensor/          calibration, normalization and line position (plain C++)
lib/Robot/               state machine and wheel mixing (plain C++)
lib/Simulation/          robot/track model, metrics, relay test (host only)
lib/Tuning/              Ziegler-Nichols rules and twiddle optimizer (host only)
src/main.cpp             wires the logic to the hardware (Arduino)
include/tuning.h         gains, speeds and timing + static_assert sanity checks
include/config.h         pins per board
test/                    Unity suites (PID, sensor, state machine, closed loop, simulation, tuning)
tools/pid_tuner.cpp      tuning CLI built by CMake
tools/*.py               serial logger, telemetry and benchmark plots (+ pytest suite)
docs/tuning.md           simulation results, auto-tuning and response plots
CMakeLists.txt           host build of tests and tools without PlatformIO (used for sanitizers)
```

The split is deliberate: only `src/main.cpp` and the pin map depend on Arduino. Everything else compiles on a PC and is tested. `Simulation` and `Tuning` are listed in `lib_ignore` for the firmware environments, so they never take flash on the robot.

## Hardware

| Component | Purpose |
|---|---|
| Arduino Uno/Nano **or** ESP32 DevKit | controller |
| Analog sensor bar (QTR-8A style) | 6 sensors on the Uno, 8 on the ESP32 |
| TB6612FNG H-bridge | 2 geared DC motors |
| Button + LED | start/stop and state indication |

| Signal | Uno/Nano | ESP32 |
|---|---|---|
| Sensors | A0–A5 | 36, 39, 34, 35, 32, 33, 25, 26 |
| Left motor (PWMA, AIN1, AIN2) | 5, 7, 8 | 16, 17, 5 |
| Right motor (PWMB, BIN1, BIN2) | 6, 4, 2 | 18, 19, 21 |
| H-bridge STBY | 12 | 22 |
| Button (internal pull-up) | 3 | 0 (BOOT) |

The LED blinks fast while calibrating, slowly when ready and stays on while running.

## Build, flash and test

```bash
pip install platformio

pio run -e uno -t upload          # Arduino Uno
pio run -e esp32dev -t upload     # ESP32
pio device monitor                # CSV telemetry (115200 baud)
pio test -e native                # logic tests on the PC
```

Without PlatformIO (only CMake and a C++17 compiler; Unity is fetched automatically):

```bash
cmake -S . -B build -DSANITIZE=ON
cmake --build build -j
ctest --test-dir build --output-on-failure
```

Telemetry (`t_ms,estado,erro,correcao,p,i,d,esquerda,direita` = time, state, error, correction, PID terms, left, right) can be plotted in the Arduino IDE Serial Plotter, or saved and plotted with the Python tools:

```bash
pip install -r tools/requirements.txt
python tools/serial_logger.py --port /dev/ttyUSB0 --seconds 20 -o pista.csv
python tools/plot_telemetry.py pista.csv --summary -o pista.png
```

The firmware uses roughly 23% of the Uno's RAM.

## Tuning on the track

Gains live in `include/tuning.h`. The error goes from -1 to +1 and the output is in PWM units (0 to 255). Out-of-range values (e.g. `BASE_SPEED > MAX_SPEED`, a filter ≥ 1) fail the build.

1. Start with `KI = 0` and `KD = 0`. Raise `KP` until the robot follows the curves, even if it oscillates
2. Raise `KD` until the oscillation ("weaving") disappears
3. Only use `KI` if the robot stays offset to one side on long straights
4. Then increase `BASE_SPEED` gradually, re-tuning `KD`

After changing gains, run the tests: the closed-loop simulation tells you right away if the new tuning still holds the line. Before going to the track at all, the simulator can suggest a starting point:

```bash
cmake -S . -B build-release -DCMAKE_BUILD_TYPE=Release && cmake --build build-release --target pid_tuner
build-release/pid_tuner simulate              # metrics of the current tuning.h on 6 scenarios
build-release/pid_tuner benchmark --csv g.csv # KP x KD grid (python tools/plot_benchmark.py g.csv)
build-release/pid_tuner twiddle               # auto-tune by coordinate descent
build-release/pid_tuner zn                    # relay experiment + Ziegler-Nichols rules
build-release/pid_tuner speed                 # highest base speed that never loses the line
```

The relay + Ziegler-Nichols PD rule lands close to the hand-tuned gains (KP 153 / KD 4.1 vs 140 / 6), while twiddle prefers more KP and less KD in the model; [docs/tuning.md](docs/tuning.md) discusses why and what that means on a real track.

## Tests

67 **Unity** tests, run on the PC:

- **PID:** proportional, saturation, integral over time, anti-windup (all three strategies, recovery time after saturation, back-calculation equilibrium), integral and rate limits, derivative, coefficient vs time-constant filter (including loops at different `dt`), reset, `dt = 0`, swapped limits, invalid filter, NaN/infinite inputs, gains and limits, `lastTerms()`
- **Sensors:** calibration required, normalization, line at the center, edges and between two sensors, 6- and 8-sensor bars, lost line keeps its side, noise ignored, sensor count bounds, calibration reset
- **Robot:** every state-machine transition, tolerance to short gaps, safety stop, `millis()` overflow, wheel mixing and its handling of invalid inputs
- **Closed loop:** the simulation library drives the real `LineSensor`, `Pid` and `mixDrive` with the gains from `tuning.h`. It checks convergence (settling time, overshoot) from a lateral offset and a 20° heading error, tracking 0.3 m radius curves both ways, every scenario of the suite with and without sensor noise and actuation delay, and, as sanity checks of the model, that the robot leaves the line with the controller disabled and oscillates with excessive delay. Flipping the steering sign makes these tests fail
- **Simulation:** track geometry, determinism per noise seed, telemetry on every step, metrics, relay experiment (and that its Ziegler-Nichols PD gains hold the line), max-speed search, and twiddle improving a bad tuning end to end
- **Tuning:** Ziegler-Nichols formulas for every rule, invalid experiments, twiddle on a known function, frozen and non-negative parameters, NaN costs and the iteration limit
- **Tools:** CTest smoke tests of `pid_tuner` and 18 pytest tests for CSV parsing (simulator and noisy serial captures), metrics, plots and the serial logger

GitHub Actions runs the tests with PlatformIO, again under `-Werror` with AddressSanitizer + UBSan, builds the firmware for **Arduino Uno and ESP32**, and produces a **tuning report** (tables in the job summary, CSVs and plots as artifacts) on every push.

## License

MIT
