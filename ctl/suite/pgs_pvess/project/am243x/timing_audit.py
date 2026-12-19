"""Summarize actual per-step PMU measurements separately from host RTT."""
import argparse
import csv
from pathlib import Path
import numpy as np


def read_case(path):
    key = path.name.removesuffix("_timing.csv")
    wave = path.with_name(key + ".csv")
    with wave.open() as file:
        columns = next(csv.reader(file))
    names = ["t", "fire", "a", "frozen", "tvi"]
    data = np.loadtxt(wave, skiprows=1, delimiter=",", ndmin=2,
                      usecols=[columns.index(name) for name in names])
    timing = np.loadtxt(path, skiprows=1, delimiter=",", ndmin=2)
    if timing.shape != (len(data), 6) or not np.array_equal(timing[:, 0], np.arange(len(data))):
        raise ValueError(f"Incomplete or repeated timing rows for {key}")
    if not np.allclose(data[:, 0], timing[:, 0] / 20000., atol=1e-10, rtol=0):
        raise ValueError(f"Record does not match the 20 kHz clock for {key}")
    if not np.all(np.isfinite(timing)) or np.any(timing[:, [1, 2, 4]] <= 0):
        raise ValueError(f"Missing target PMU measurements in {key}")
    _, fired, a, frozen, tvi = data.T
    masks = {
        "all": np.ones(len(data), dtype=bool),
        "trigger": np.diff(fired > 0, prepend=False) & (fired > 0),
        "transition": (a > 0) & (a < 1) & (frozen == 0) & (tvi == 0),
        "protected": (frozen > 0) | (tvi > 0),
    }
    return key, masks, timing[:, 1:]


def metrics(key, window, raw, mhz):
    row = {"case": key, "window": window, "steps": len(raw)}
    for index, name in enumerate(["pv", "ess", "ipc_residual", "total", "rtt"]):
        v = raw[:, index]
        if index < 4:
            row[f"{name}_max_cycles"] = int(v.max())
            v = v / mhz
        row[f"{name}_mean_us"] = round(v.mean(), 6)
        row[f"{name}_p99_us"] = round(np.percentile(v, 99, method="inverted_cdf"), 6)
        row[f"{name}_max_us"] = round(v.max(), 6)
    row["ess_ge_25us"] = int((raw[:, 1] >= 25 * mhz).sum())
    row["total_ge_50us"] = int((raw[:, 3] >= 50 * mhz).sum())
    return row


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path, help="Matching <key>.csv and <key>_timing.csv files")
    parser.add_argument("--mhz", type=float, default=800., help="Target CPU clock, verified at boot")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    if not 0 < args.mhz < 10000:
        parser.error("Check the measured core frequency")
    groups, rows = {}, []
    for path in sorted(args.folder.glob("*_timing.csv")):
        key, masks, timing = read_case(path)
        for window, mask in masks.items():
            if mask.any():
                sample = timing[mask]
                groups.setdefault(window, []).append(sample)
                rows.append(metrics(key, window, sample, args.mhz))
    if not rows:
        parser.error("No timing records found")
    rows.extend(metrics("aggregate", name, np.vstack(parts), args.mhz) for name, parts in groups.items())
    with args.output.open("w", encoding="utf-8", newline="") as file:
        writer = csv.DictWriter(file, fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)


if __name__ == "__main__":
    main()

