"""Tests for the Python telemetry tools (run with: python -m pytest tools/tests)."""

import io
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import plot_benchmark  # noqa: E402
import plot_telemetry  # noqa: E402
import serial_logger  # noqa: E402
from telemetry import load, parse, select, summarize  # noqa: E402

SIM_CSV = """run,t_s,distance_m,offset_mm,heading_deg,curvature,error,line_found,p,i,d,correction,left,right
a,0.000,0.0000,15.000,0.000,0.000,0.5000,1,70.00,0.00,0.00,70.00,220,80
a,0.004,0.0014,14.900,-0.500,0.000,0.4000,1,56.00,0.00,-3.00,53.00,203,97
a,0.008,0.0028,14.500,-1.000,0.000,0.0100,1,1.40,0.00,-1.00,0.40,150,150
b,0.000,0.0000,0.000,-20.000,0.000,-1.0000,0,-140.00,0.00,0.00,-255.00,0,255
b,0.004,0.0014,-0.500,-19.000,0.000,-0.2000,1,-28.00,0.00,5.00,-23.00,127,173
"""

FIRMWARE_CSV = """boot ok
t_ms,estado,erro,correcao,p,i,d,esquerda,direita
1000,CORRENDO,0.100,14.0,14.0,0.0,0.0,164,136
1050,CORRENDO,-0.050,-7.5,-7.0,0.0,-0.5,142,158
garbage line
1100,CORRENDO,0.000,0.0,0.0,0.0,0.0,150,150
1150,PARADO,0.000,0.0
"""


def test_parse_simulator_csv_splits_runs():
    runs = parse(SIM_CSV)
    assert list(runs) == ["a", "b"]
    assert len(runs["a"]) == 3
    assert runs["a"].offset_mm == [15.0, 14.9, 14.5]
    assert runs["b"].correction[0] == -255.0
    assert runs["a"].t == pytest.approx([0.0, 0.004, 0.008])


def test_parse_firmware_csv_skips_noise_and_rebases_time():
    runs = parse(FIRMWARE_CSV, default_name="pista")
    run = runs["pista"]
    assert len(run) == 3  # boot message, garbage and the truncated row are dropped
    assert run.t == pytest.approx([0.0, 0.05, 0.1])
    assert run.state == ["CORRENDO"] * 3
    assert run.offset_mm == []
    assert run.left == [164.0, 142.0, 150.0]


def test_parse_without_header_fails():
    with pytest.raises(ValueError):
        parse("1,2,3\n4,5,6\n")


def test_non_finite_values_are_dropped():
    runs = parse(SIM_CSV + "a,0.012,0.0042,nan,0,0,0.1,1,0,0,0,0,150,150\n")
    assert len(runs["a"]) == 3


def test_summarize():
    s = summarize(parse(SIM_CSV)["a"])
    assert s["samples"] == 3
    assert s["max_abs_error"] == pytest.approx(0.5)
    assert s["rms_error"] == pytest.approx(((0.25 + 0.16 + 0.0001) / 3) ** 0.5)
    assert s["saturated_fraction"] == 0.0
    assert s["settling_time_s"] == pytest.approx(0.004)
    assert s["max_abs_offset_mm"] == pytest.approx(15.0)
    assert summarize(parse(SIM_CSV)["b"])["saturated_fraction"] == pytest.approx(0.5)


def test_select_runs():
    runs = parse(SIM_CSV)
    assert list(select(runs, ["b"])) == ["b"]
    assert select(runs, None) is runs
    with pytest.raises(KeyError):
        select(runs, ["zzz"])


def test_plot_telemetry_writes_png(tmp_path):
    sim = tmp_path / "sim.csv"
    sim.write_text(SIM_CSV)
    out = tmp_path / "out" / "plot.png"
    assert plot_telemetry.main([str(sim), "-o", str(out), "--summary", "--title", "test"]) == 0
    assert out.read_bytes()[:8] == b"\x89PNG\r\n\x1a\n"

    fw = tmp_path / "pista.csv"
    fw.write_text(FIRMWARE_CSV)
    single = tmp_path / "single.png"
    assert plot_telemetry.main([str(fw), "-o", str(single), "--max-time", "0.1"]) == 0
    assert single.stat().st_size > 1000
    assert list(load(fw)) == ["pista"]


def test_plot_telemetry_prefixes_runs_of_several_files(tmp_path, capsys):
    first, second = tmp_path / "shipped.csv", tmp_path / "tuned.csv"
    first.write_text(SIM_CSV)
    second.write_text(SIM_CSV)
    out = tmp_path / "compare.png"
    assert plot_telemetry.main([str(first), str(second), "--runs", "shipped/a,tuned/a", "--summary",
                                "-o", str(out)]) == 0
    printed = capsys.readouterr().out
    assert "| shipped/a |" in printed and "| tuned/a |" in printed
    assert out.exists()


def test_plot_telemetry_rejects_unknown_run(tmp_path):
    sim = tmp_path / "sim.csv"
    sim.write_text(SIM_CSV)
    with pytest.raises(SystemExit):
        plot_telemetry.main([str(sim), "--runs", "nope", "-o", str(tmp_path / "x.png")])


def test_benchmark_heatmap(tmp_path):
    grid = tmp_path / "grid.csv"
    rows = ["kp,kd,cost,rms_error,max_offset_mm,time_lost_s,mean_slew,completed"]
    for kp in (100, 150, 200):
        for kd in (0, 5):
            rows.append(f"{kp},{kd},{abs(kp - 150) / 100 + kd / 10:.3f},0.1,5,0,1,6")
    grid.write_text("\n".join(rows) + "\n")

    kps, kds, values = plot_benchmark.load_grid(grid)
    assert kps == [100.0, 150.0, 200.0] and kds == [0.0, 5.0]
    assert plot_benchmark.best_cell(kps, kds, values) == (150.0, 0.0, 0.0)

    out = tmp_path / "heat.png"
    assert plot_benchmark.main([str(grid), "-o", str(out), "--kp", "140", "--kd", "6"]) == 0
    assert out.read_bytes()[:4] == b"\x89PNG"


@pytest.mark.parametrize("line,ok", [
    ("1000,CORRENDO,0.100,14.0,14.0,0.0,0.0,164,136", True),
    ("1000,CORRENDO,0.100,14.0", False),
    ("abc,CORRENDO,0.1,1,1,0,0,1,1", False),
    ("1000,CORRENDO,x,14.0,14.0,0.0,0.0,164,136", False),
    ("1000,123,0.1,1,1,0,0,1,1", False),
    ("t_ms,estado,erro,correcao,p,i,d,esquerda,direita", False),
])
def test_is_data_line(line, ok):
    assert serial_logger.is_data_line(line) is ok


def test_log_lines_filters_and_limits():
    lines = iter([b"boot\r\n", b"1000,CORRENDO,0.1,1,1,0,0,151,149\r\n", b"\xff\xfe junk\n",
                  b"1050,CORRENDO,0.2,2,2,0,0,152,148\r\n", b"1100,CORRENDO,0.3,3,3,0,0,153,147\r\n"])
    out = io.StringIO()
    written = serial_logger.log_lines(lambda: next(lines, b""), out, max_lines=2)
    assert written == 2
    text = out.getvalue().splitlines()
    assert text[0] == serial_logger.HEADER_LINE
    assert text[1].startswith("1000,") and text[2].startswith("1050,")
    # what the logger writes is readable by the plotting code
    assert len(parse(out.getvalue())["robot"]) == 2


def test_log_lines_stops_at_the_deadline():
    now = [0.0]

    def clock():
        now[0] += 1.0
        return now[0]

    written = serial_logger.log_lines(lambda: b"", io.StringIO(), seconds=5.0, clock=clock)
    assert written == 0
    assert now[0] >= 5.0
