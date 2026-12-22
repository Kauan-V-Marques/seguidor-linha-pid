#!/usr/bin/env bash
# Regenerates the plots and tables in docs/tuning.md from the simulation.
# Usage: tools/make_docs_plots.sh [build-dir]   (needs CMake, a C++17 compiler and matplotlib)
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
BUILD="${1:-$ROOT/build-release}"
OUT="$ROOT/docs/img"
DATA="$(mktemp -d)"
trap 'rm -rf "$DATA"' EXIT

cmake -S "$ROOT" -B "$BUILD" -DCMAKE_BUILD_TYPE=Release >/dev/null
cmake --build "$BUILD" --target pid_tuner -j >/dev/null
TUNER="$BUILD/pid_tuner"
mkdir -p "$OUT"

# Gains suggested by the auto-tuners (parsed from their own output)
read -r TW_KP TW_KD < <("$TUNER" twiddle | awk -F'[ =f;]+' '/^constexpr float KP/ {kp=$4} /^constexpr float KD/ {kd=$4} END {print kp, kd}')
read -r ZN_KP ZN_KD < <("$TUNER" zn | awk -F'|' '$2 ~ /^ PD / {gsub(/ /, "", $3); gsub(/ /, "", $5); print $3, $5}')
echo "twiddle: KP=$TW_KP KD=$TW_KD | Ziegler-Nichols PD: KP=$ZN_KP KD=$ZN_KD"

"$TUNER" simulate --csv "$DATA/shipped.csv" >/dev/null
"$TUNER" simulate --kp "$TW_KP" --kd "$TW_KD" --csv "$DATA/twiddle.csv" >/dev/null
"$TUNER" simulate --kp "$ZN_KP" --kd "$ZN_KD" --csv "$DATA/ziegler_nichols.csv" >/dev/null
"$TUNER" windup --csv "$DATA/windup.csv" >/dev/null
"$TUNER" benchmark --csv "$DATA/grid.csv" >/dev/null

PLOT="python3 $ROOT/tools/plot_telemetry.py"
$PLOT "$DATA/shipped.csv" "$DATA/twiddle.csv" "$DATA/ziegler_nichols.csv" \
    --runs shipped/offset_15mm,twiddle/offset_15mm,ziegler_nichols/offset_15mm \
    --max-time 1.5 --title "15 mm lateral offset: shipped vs auto-tuned gains" -o "$OUT/step_response.png"
$PLOT "$DATA/shipped.csv" --runs competition_lap \
    --title "Competition lap with the shipped gains (noise 20 ADC, 12 ms delay)" -o "$OUT/competition_lap.png"
$PLOT "$DATA/windup.csv" --max-time 6 \
    --title "Anti-windup strategies after a sharp corner (KI = 1500)" -o "$OUT/anti_windup.png"
python3 "$ROOT/tools/plot_benchmark.py" "$DATA/grid.csv" --kp 140 --kd 6 --vmax 2.5 -o "$OUT/benchmark.png"
