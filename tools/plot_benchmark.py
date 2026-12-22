#!/usr/bin/env python3
"""Heatmap of the gain benchmark (``pid_tuner benchmark --csv grid.csv``).

    python tools/plot_benchmark.py grid.csv -o docs/img/benchmark.png --kp 140 --kd 6
"""

from __future__ import annotations

import argparse
import csv
import sys
from pathlib import Path
from typing import Dict, List, Optional, Tuple

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402


def load_grid(path: Path, metric: str = "cost") -> Tuple[List[float], List[float], List[List[float]]]:
    values: Dict[Tuple[float, float], float] = {}
    with open(path, newline="", encoding="utf-8") as handle:
        for row in csv.DictReader(handle):
            values[(float(row["kp"]), float(row["kd"]))] = float(row[metric])
    if not values:
        raise ValueError(f"{path} has no rows")
    kps = sorted({kp for kp, _ in values})
    kds = sorted({kd for _, kd in values})
    grid = [[values.get((kp, kd), float("nan")) for kp in kps] for kd in kds]
    return kps, kds, grid


def best_cell(kps: List[float], kds: List[float], grid: List[List[float]]) -> Tuple[float, float, float]:
    cells = [(grid[r][c], kps[c], kds[r]) for r in range(len(kds)) for c in range(len(kps)) if grid[r][c] == grid[r][c]]
    cost, kp, kd = min(cells)
    return kp, kd, cost


def plot(path: Path, output: Path, metric: str = "cost", kp: Optional[float] = None, kd: Optional[float] = None,
         vmax: Optional[float] = None) -> Path:
    kps, kds, grid = load_grid(path, metric)
    best_kp, best_kd, best = best_cell(kps, kds, grid)

    fig, ax = plt.subplots(figsize=(9, 5), constrained_layout=True)
    # cell edges half a step around each grid value, so markers sit at cell centres
    half_kp = (kps[1] - kps[0]) / 2 if len(kps) > 1 else 0.5
    half_kd = (kds[1] - kds[0]) / 2 if len(kds) > 1 else 0.5
    image = ax.imshow(grid, origin="lower", aspect="auto", cmap="viridis_r", vmax=vmax,
                      extent=(kps[0] - half_kp, kps[-1] + half_kp, kds[0] - half_kd, kds[-1] + half_kd))
    fig.colorbar(image, ax=ax, label=f"{metric} (lower is better)")
    ax.plot(best_kp, best_kd, marker="*", color="red", markersize=14, linestyle="none",
            label=f"best: KP={best_kp:g}, KD={best_kd:g} ({best:.3f})")
    if kp is not None and kd is not None:
        ax.plot(kp, kd, marker="o", color="white", markeredgecolor="black", markersize=9, linestyle="none",
                label=f"tuning.h: KP={kp:g}, KD={kd:g}")
    ax.set_xlabel("KP")
    ax.set_ylabel("KD")
    ax.set_title("Gain benchmark over the scenario suite")
    ax.legend(loc="upper right", fontsize="small")

    output = Path(output)
    output.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(output, dpi=110)
    plt.close(fig)
    return output


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("csv", type=Path)
    parser.add_argument("-o", "--output", type=Path, default=Path("benchmark.png"))
    parser.add_argument("--metric", default="cost", help="column to plot (cost, rms_error, max_offset_mm, ...)")
    parser.add_argument("--kp", type=float, help="mark the shipped KP")
    parser.add_argument("--kd", type=float, help="mark the shipped KD")
    parser.add_argument("--vmax", type=float, help="clip the colour scale (outliers hide the detail)")
    args = parser.parse_args(argv)
    print(f"wrote {plot(args.csv, args.output, args.metric, args.kp, args.kd, args.vmax)}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
