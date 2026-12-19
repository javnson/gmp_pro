"""Cross-check an actual C++ PWM/MNA run against an independent modal solution."""
import argparse
import csv
from pathlib import Path
import subprocess
import numpy as np

from validate_lc import ABC, DC, TRIP, TS, W, exact, network


def reference():
    pre, post = [network(scr, .1) for scr in TRIP]
    vc = 1 / (1 + 1j * pre[6] * pre[7])
    ig = 1.45 - 1j * pre[6] * vc
    source = 1 - complex(pre[4], pre[5]) * ig
    x0 = (np.array([.6, .85, ig, vc])[:, None] * ABC).real
    phasor = np.array([1.006 + .069j, 1.0085 + .0425j])
    spans, levels, grid, indices = [], [], [], []
    for k in range(1200):
        if k == 400:
            cut = len(spans)
        cmd = (np.exp(1j * W * (k + .5) * TS) * phasor[:, None] * ABC).real
        common = .5 * (cmd.max(axis=1) + cmd.min(axis=1))
        widths = np.floor((.5 + (cmd - common[:, None]) / DC) * 2500 + .5)
        # Integer edge list independent of all MNA substeps and the CCTL grid.
        edges = np.unique(np.r_[0, 5000, (2500-widths).ravel(), (2500+widths).ravel()])
        centers = (edges[:-1] + edges[1:]) / 2
        pulse = (abs(centers[:, None, None] - 2500) < widths) * DC
        levels.extend(pulse - pulse.mean(axis=2, keepdims=True))
        spans.extend(TS * np.diff(edges) / 5000)
        grid.extend(np.exp(1j * W * TS * (k + edges[:-1, None] / 5000)) * source * ABC)
        indices.append(len(spans) - 1)
    h, cmd, eg = map(np.asarray, (spans, levels, grid))
    left = exact(pre, x0, h[:cut], cmd[:cut], eg[:cut])
    right = exact(post, left[-1], h[cut:], cmd[cut:], eg[cut:])
    return np.concatenate((left, right))[indices].reshape(1200, 12)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--exe", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    args.out.mkdir(exist_ok=True, parents=True)
    data = args.out / "edge_states.csv"
    with data.open("wb") as stream:
        subprocess.run([args.exe.resolve()], stdout=stream, check=True)
    ref = reference()
    rows = np.loadtxt(data, delimiter=",").reshape(20, 1200, 17)
    with (args.out / "edge_benchmark.csv").open("w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(["steps", "edge_steps", "base_us", "intervals_per_cycle",
                         "pc_us_per_cycle", "max_i_pu", "max_vc_pu", "rms_i_pu"])
        for block in rows:
            n, m, intervals, seconds = block[0, :4]
            err = abs(block[:, 5:] - ref)
            if not np.array_equal(block[:, 4], np.arange(1200)) or not np.isfinite(err).all():
                raise ArithmeticError("bad cycle sequence or non-finite state")
            if err.max() > 3.e-4 or (n >= 50 and err.max() > 1.e-6):
                raise ArithmeticError(f"excessive LC error at n={n}, m={m}")
            values = [int(n), int(m), TS * 1e6 / n, intervals / 1200, seconds * 1e6 / 1200,
                      err[:, :9].max(), err[:, 9:].max(), np.sqrt((err[:, :9] ** 2).mean())]
            print(" ".join(f"{x:.6g}" for x in values))
            writer.writerow(values)


if __name__ == "__main__":
    main()
