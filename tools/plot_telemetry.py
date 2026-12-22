#!/usr/bin/env python3
"""Plots line-follower telemetry (simulator or firmware CSV) as response curves.

Examples::

    # simulated runs exported by the tuner
    build/pid_tuner simulate --csv sim.csv
    python tools/plot_telemetry.py sim.csv --runs offset_15mm,heading_-20deg -o response.png

    # a real run captured from the robot
    python tools/serial_logger.py --port /dev/ttyUSB0 --seconds 20 -o pista.csv
    python tools/plot_telemetry.py pista.csv -o pista.png --summary
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path
from typing import Dict, Optional

import matplotlib

matplotlib.use("Agg")  # headless: CI and SSH sessions
import matplotlib.pyplot as plt  # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parent))
from telemetry import Run, load, select, summarize  # noqa: E402


def plot(runs: Dict[str, Run], output: Path, title: Optional[str] = None, max_time: Optional[float] = None) -> Path:
    has_offset = any(run.offset_mm for run in runs.values())
    rows = 4 if has_offset else 3
    fig, axes = plt.subplots(rows, 1, figsize=(10, 2.4 * rows), sharex=True, constrained_layout=True)
    ax_iter = iter(axes)

    if has_offset:
        ax = next(ax_iter)
        for run in runs.values():
            if run.offset_mm:
                ax.plot(run.t, run.offset_mm, label=run.name, linewidth=1.2)
        ax.axhline(0.0, color="0.6", linewidth=0.8)
        ax.set_ylabel("axle offset (mm)")
        ax.legend(loc="upper right", fontsize="small")

    ax = next(ax_iter)
    for run in runs.values():
        ax.plot(run.t, run.error, label=run.name, linewidth=1.0)
    ax.axhline(0.0, color="0.6", linewidth=0.8)
    ax.set_ylabel("sensor error")
    ax.set_ylim(-1.05, 1.05)
    if not has_offset:
        ax.legend(loc="upper right", fontsize="small")

    ax = next(ax_iter)
    if len(runs) == 1:
        run = next(iter(runs.values()))
        ax.plot(run.t, run.p, label="P", linewidth=0.9)
        ax.plot(run.t, run.i, label="I", linewidth=0.9)
        ax.plot(run.t, run.d, label="D", linewidth=0.9)
        ax.plot(run.t, run.correction, label="output", color="k", linewidth=1.2)
        ax.legend(loc="upper right", fontsize="small", ncol=4)
    else:
        for run in runs.values():
            ax.plot(run.t, run.correction, label=run.name, linewidth=1.0)
    ax.set_ylabel("PID output (PWM)")

    ax = next(ax_iter)
    for run in runs.values():
        prefix = f"{run.name} " if len(runs) > 1 else ""
        ax.plot(run.t, run.left, label=f"{prefix}left", linewidth=0.9)
        ax.plot(run.t, run.right, label=f"{prefix}right", linewidth=0.9, linestyle="--")
    ax.set_ylabel("motor PWM")
    ax.set_xlabel("time (s)")
    ax.legend(loc="upper right", fontsize="small", ncol=2)

    if max_time is not None:
        axes[-1].set_xlim(0.0, max_time)
    for a in axes:
        a.grid(True, alpha=0.3)
    if title:
        fig.suptitle(title)

    output = Path(output)
    output.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(output, dpi=110)
    plt.close(fig)
    return output


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("csv", nargs="+", type=Path, help="telemetry CSV file(s)")
    parser.add_argument("-o", "--output", type=Path, default=Path("telemetry.png"))
    parser.add_argument("--runs", help="comma-separated run names to plot (default: all); with several "
                                       "files the names are <file stem>/<run>")
    parser.add_argument("--title")
    parser.add_argument("--max-time", type=float, help="limit the x axis to this many seconds")
    parser.add_argument("--summary", action="store_true", help="print metrics of every run")
    args = parser.parse_args(argv)

    runs: Dict[str, Run] = {}
    for path in args.csv:
        for name, run in load(path).items():
            if len(args.csv) > 1:  # several files: name runs "<file stem>/<run>"
                name = run.name = f"{path.stem}/{name}"
            runs[name] = run
    try:
        runs = select(runs, args.runs.split(",") if args.runs else None)
    except KeyError as error:
        parser.error(str(error.args[0]))
    if not runs:
        parser.error("no samples found")

    if args.summary:
        print("| run | samples | RMS error | max error | saturated | settle s |")
        print("|---|---|---|---|---|---|")
        for run in runs.values():
            s = summarize(run)
            print(f"| {run.name} | {s['samples']} | {s['rms_error']:.3f} | {s['max_abs_error']:.3f} | "
                  f"{100 * s['saturated_fraction']:.1f}% | {s['settling_time_s']:.2f} |")

    print(f"wrote {plot(runs, args.output, args.title, args.max_time)}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
