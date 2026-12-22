#!/usr/bin/env python3
"""Saves the robot's serial telemetry to a CSV file.

    pip install pyserial
    python tools/serial_logger.py --port /dev/ttyUSB0 --seconds 30 -o pista.csv

Boot messages and partial lines are dropped; the output always starts with the
firmware header, so it can go straight into ``plot_telemetry.py``.
"""

from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path
from typing import Callable, Optional, TextIO

sys.path.insert(0, str(Path(__file__).resolve().parent))
from telemetry import FIRMWARE_HEADER  # noqa: E402

HEADER_LINE = ",".join(FIRMWARE_HEADER)


def is_data_line(line: str) -> bool:
    """A telemetry row: right number of fields, numeric timestamp and values."""
    fields = line.strip().split(",")
    if len(fields) != len(FIRMWARE_HEADER):
        return False
    try:
        int(fields[0])
        for value in fields[2:]:
            float(value)
    except ValueError:
        return False
    return fields[1].isalpha()


def log_lines(readline: Callable[[], bytes], out: TextIO, max_lines: Optional[int] = None,
              seconds: Optional[float] = None, clock: Callable[[], float] = time.monotonic) -> int:
    """Copies telemetry rows from `readline` to `out`. Returns how many rows were written."""
    out.write(HEADER_LINE + "\n")
    written = 0
    deadline = clock() + seconds if seconds is not None else None
    while (max_lines is None or written < max_lines) and (deadline is None or clock() < deadline):
        raw = readline()
        if not raw:
            if deadline is None:
                break  # end of a finite stream (or a read timeout without a time limit)
            continue
        line = raw.decode("utf-8", errors="replace").strip()
        if is_data_line(line):
            out.write(line + "\n")
            written += 1
    out.flush()
    return written


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--port", required=True, help="e.g. /dev/ttyUSB0 or COM3")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--seconds", type=float, default=30.0)
    parser.add_argument("-o", "--output", type=Path, default=Path("telemetria.csv"))
    args = parser.parse_args(argv)

    try:
        import serial  # pyserial
    except ImportError:
        parser.error("pyserial is not installed: pip install pyserial")

    with serial.Serial(args.port, args.baud, timeout=0.5) as port, open(args.output, "w", encoding="utf-8") as out:
        rows = log_lines(port.readline, out, seconds=args.seconds)
    print(f"saved {rows} rows to {args.output}")
    return 0 if rows else 1


if __name__ == "__main__":
    sys.exit(main())
