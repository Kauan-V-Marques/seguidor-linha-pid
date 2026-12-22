"""Shared parsing of telemetry CSV files.

Two formats are understood:

* simulator (``pid_tuner simulate --csv``)::

    run,t_s,distance_m,offset_mm,heading_deg,curvature,error,line_found,p,i,d,correction,left,right

* firmware serial output (``tools/serial_logger.py``)::

    t_ms,estado,erro,correcao,p,i,d,esquerda,direita

Both are loaded into :class:`Run` objects with the same field names, so the plotting
code does not care where the data came from.
"""

from __future__ import annotations

import csv
import io
import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Dict, Iterable, List, Optional

FIRMWARE_HEADER = ["t_ms", "estado", "erro", "correcao", "p", "i", "d", "esquerda", "direita"]
SIMULATOR_HEADER_START = ["run", "t_s"]


@dataclass
class Run:
    name: str
    t: List[float] = field(default_factory=list)            # seconds from the first sample
    error: List[float] = field(default_factory=list)        # sensor error in [-1, 1]
    correction: List[float] = field(default_factory=list)   # PID output (PWM)
    p: List[float] = field(default_factory=list)
    i: List[float] = field(default_factory=list)
    d: List[float] = field(default_factory=list)
    left: List[float] = field(default_factory=list)
    right: List[float] = field(default_factory=list)
    offset_mm: List[float] = field(default_factory=list)    # simulator only
    state: List[str] = field(default_factory=list)          # firmware only

    def __len__(self) -> int:
        return len(self.t)


def _float(value: str) -> float:
    number = float(value)
    if not math.isfinite(number):
        raise ValueError(f"non-finite value {value!r}")
    return number


def parse(text: str, default_name: str = "robot") -> Dict[str, Run]:
    """Parses CSV text in either format. Malformed rows (serial noise, partial lines)
    are skipped; a file without a known header raises ValueError."""
    reader = csv.reader(io.StringIO(text))
    header: Optional[List[str]] = None
    runs: Dict[str, Run] = {}
    origin: Dict[str, float] = {}

    for row in reader:
        row = [cell.strip() for cell in row]
        if not row or not any(row):
            continue
        if header is None:
            if row[: len(SIMULATOR_HEADER_START)] == SIMULATOR_HEADER_START or row == FIRMWARE_HEADER:
                header = row
            continue  # lines before the header are boot messages
        if len(row) != len(header):
            continue
        record = dict(zip(header, row))
        try:
            if "run" in record:
                name = record["run"] or default_name
                t = _float(record["t_s"])
                values = dict(
                    error=_float(record["error"]), correction=_float(record["correction"]),
                    p=_float(record["p"]), i=_float(record["i"]), d=_float(record["d"]),
                    left=_float(record["left"]), right=_float(record["right"]),
                )
                offset = _float(record["offset_mm"])
                state = None
            else:
                name = default_name
                t = _float(record["t_ms"]) / 1000.0
                values = dict(
                    error=_float(record["erro"]), correction=_float(record["correcao"]),
                    p=_float(record["p"]), i=_float(record["i"]), d=_float(record["d"]),
                    left=_float(record["esquerda"]), right=_float(record["direita"]),
                )
                offset = None
                state = record["estado"]
        except (KeyError, ValueError):
            continue

        run = runs.setdefault(name, Run(name))
        origin.setdefault(name, t)
        run.t.append(t - origin[name])
        for key, value in values.items():
            getattr(run, key).append(value)
        if offset is not None:
            run.offset_mm.append(offset)
        if state is not None:
            run.state.append(state)

    if header is None:
        raise ValueError("no telemetry header found (expected simulator or firmware CSV)")
    return runs


def load(path: Path) -> Dict[str, Run]:
    return parse(Path(path).read_text(encoding="utf-8", errors="replace"), default_name=Path(path).stem)


def summarize(run: Run, saturation: float = 254.0, settle_band: float = 0.05) -> Dict[str, float]:
    """Basic step-response style metrics of one run."""
    n = len(run)
    if n == 0:
        return {"samples": 0}
    rms = math.sqrt(sum(e * e for e in run.error) / n)
    saturated = sum(1 for c in run.correction if abs(c) >= saturation) / n
    settle = 0.0
    for t, e in zip(run.t, run.error):
        if abs(e) > settle_band:
            settle = t
    return {
        "samples": n,
        "duration_s": run.t[-1] - run.t[0],
        "rms_error": rms,
        "max_abs_error": max(abs(e) for e in run.error),
        "saturated_fraction": saturated,
        "settling_time_s": settle,
        "max_abs_offset_mm": max((abs(o) for o in run.offset_mm), default=float("nan")),
    }


def select(runs: Dict[str, Run], names: Optional[Iterable[str]]) -> Dict[str, Run]:
    if not names:
        return runs
    wanted = list(names)
    missing = [n for n in wanted if n not in runs]
    if missing:
        raise KeyError(f"unknown run(s): {', '.join(missing)}; available: {', '.join(runs)}")
    return {n: runs[n] for n in wanted}
