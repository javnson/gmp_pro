"""Local PIL protocol, sensor, PWM and edge-grid regression. No board or third-party packages."""
import csv
import math
import os
from pathlib import Path
import subprocess
import sys
import tempfile


TS = 1 / 20_000
TICKS = 32
STEPS = 16
PERIOD = 128  # Deliberately coarse to exercise coincident switching.
DC = 800 / (400 * math.sqrt(2 / 3))


def require(ok, message):
    if not ok:
        raise AssertionError(message)


def run(exe, *options, error=None):
    proc = subprocess.run([exe, "transport=local", f"t={TICKS*TS}", *options],
                          capture_output=True, timeout=20)
    if error is None:
        require(proc.returncode == 0, proc.stderr)
    else:
        require(proc.returncode == 1 and error.encode() in proc.stderr, (options, proc.stderr))


def rows(file):
    with open(file, newline="", encoding="ascii") as stream:
        return list(csv.DictReader(stream))


def sensors(k, row, io):
    # Synchronous average mode. Reconstruct all 23 analog inputs from the
    # logged physical states, independently of the ADC conversion routine.
    abc = []
    for d, q in (("vd", "vq"), ("vd", "vq"), ("bd", "bq"), ("pd", "pq"),
                 ("gd", "gq"), ("gmd", "gmq"), ("vcd", "vcq")):
        for phase in range(3):
            angle = 2 * math.pi * (50 * k * TS - phase / 3)
            abc.append(float(row[d]) * math.cos(angle) - float(row[q]) * math.sin(angle))
    require(int(io["clip"]) == int(row["clip"]) == 0, "unexpected clipping")
    for i, value in enumerate(abc + [DC, DC]):
        code = int(io[f"adc{i}"])
        span = 8 if 12 <= i < 18 or i >= 21 else 4
        expected = value * 65536 / span + (0 if i >= 21 else 32768)
        # Allow CSV rounding at an exact code boundary.
        require(0 <= code < 65536 and -1e-6 <= expected - code <= 1.000001,
                ("ADC channel mismatch", k, i, code, expected))


def check_grid(k, active, parts, raw, edges):
    # Build an independent integer edge list from the six upper-switch widths.
    events = {}
    for i, duty in enumerate(active):
        width = round(PERIOD * duty)
        require(0 < width < PERIOD and duty == width / PERIOD, "invalid active duty")
        for tick in (PERIOD - width, PERIOD + width):
            events[tick] = events.get(tick, 0) | (1 << i)
    grid = sorted(set(range(0, 2 * PERIOD + 1, 2 * PERIOD // STEPS)) | set(events))
    intervals = []
    for a, b in zip(grid, grid[1:]):
        n = parts if a in events or b in events else 1
        for j in range(n):
            start = (k + (a + (b - a) * j / n) / (2 * PERIOD)) * TS
            end = (k + (a + (b - a) * (j + 1) / n) / (2 * PERIOD)) * TS
            intervals.append((a if j == 0 else None, start, end))

    mask = 0
    elapsed = 0.
    for index, (tick, left, right) in enumerate(intervals):
        record = next(raw)
        t0, t1 = float(record["start"]), float(record["end"])
        require(t1 > t0 and max(abs(t0-left), abs(t1-right)) < 1e-14, ("MNA interval", k, index))
        elapsed += t1-t0
        if tick in events:
            edge = next(edges)
            before = left - intervals[index-1][1]
            require(max(abs(float(edge["t_edge"])-left), abs(float(edge["dt_before"])-before),
                        abs(float(edge["dt_after"])-(right-left))) < 1e-14, ("edge timing", k, tick))
            require(int(edge["state_before"]) == mask and int(edge["changed"]) == events[tick],
                    ("wrong transition", k, tick))
            mask ^= events[tick]
            require(int(edge["state_after"]) == mask, "wrong effective pole state")
        for shift, field in ((0, "bridge_b"), (3, "bridge_p")):
            state = (mask >> shift) & 7
            volts = DC * ((state & 1) - bin(state).count("1") / 3)
            require(abs(float(record[field])-volts) < 1e-8, ("bridge voltage", k, field))
    require(mask == 0 and abs(elapsed-TS) < 1e-14, ("period coverage", k))
    return sum(bool(x & (x - 1)) for x in events.values())


def check(exe, parts):
    config = [f"period={PERIOD}", f"steps={STEPS}", f"edge_steps={parts}",
              "adc=16", "plain=0", "lc=1", "pwm=1", "diag=1", "mode=fixed"]
    run(exe, *config, "audit=0", "out=baseline.csv")
    run(exe, *config, "audit=1", "out=trace.csv", "io=io.csv", "edges=edges.csv",
        "raw=raw.csv", "rawstart=0", f"rawend={TICKS*TS}")
    # audit issues a duplicate and a gap at k=0. Neither can consume a tick.
    require(Path("trace.csv").read_bytes() == Path("baseline.csv").read_bytes(), "audit changed state")
    trace, channels = rows("trace.csv"), rows("io.csv")
    require(len(trace) == len(channels) == TICKS, "control count")
    raw, edges = iter(rows("raw.csv")), iter(rows("edges.csv"))
    shared, previous = 0, None
    for k, (row, io) in enumerate(zip(trace, channels)):
        require(int(io["k"]) == k and abs(float(row["t"])-k*TS) < 1e-14, "control rate")
        sensors(k, row, io)
        active = [float(io[f"active{i}"]) for i in range(6)]
        if previous is not None:
            require(active == previous, ("shadow not latched after one tick", k))
        previous = [float(io[f"shadow{i}"]) for i in range(6)]
        require(previous == [float(row["d"+unit+"_"+phase]) for unit in "bp" for phase in "abc"],
                "inconsistent returned PWM")
        shared += check_grid(k, active, parts, raw, edges)
    require(next(raw, None) is None and next(edges, None) is None and shared > 0, "unmatched events")
    print(f"PASS: edge_steps={parts}, {TICKS} ticks, {shared} simultaneous events")


def main():
    exe = Path(sys.argv[1]).resolve()
    with tempfile.TemporaryDirectory(prefix="pvess_pil_") as tmp:
        # Each subprocess uses relative ASCII paths in a private directory.
        old = Path.cwd()
        try:
            os.chdir(tmp)
            for parts in (1, 4):
                check(exe, parts)
            for bad in ("edge_steps=0", "edge_steps=65", "steps=0"):
                run(exe, bad, error="out of range")
            for bad in ("adc=12", "period=1", "pwm=0"):
                run(exe, bad, error="requires LC PWM")
            run(exe, "out=same.csv", "io=same.csv", error="duplicate file path")
            Path("short.bin").write_bytes(b"\0" * 23)
            run(exe, "replay=short.bin", error="replay requires")
        finally:
            os.chdir(old)


if __name__ == "__main__":
    main()
