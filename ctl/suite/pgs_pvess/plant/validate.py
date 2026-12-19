"""Independent tests of the compiled PVESS plant. Write only below --out."""
import argparse
import csv
import json
from pathlib import Path
import subprocess
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
sys.dont_write_bytecode = True
sys.path.insert(0, str(HERE.parents[3] / "tools" / "cctl_studio" / "mna_solver"))
import mna_solver as mna  # noqa: E402


W = 2 * np.pi * 50.0
TS = 1 / 20000.0
VDC = 800 / (400 * np.sqrt(2 / 3))
PHASE = np.exp(-2j * np.pi * np.arange(3) / 3)


def params(xb, xp, scr):
    xg = 0.5 / (scr * np.sqrt(1.01))
    return np.array([0.01, xb, 0.01, xp, 0.1 * xg, xg])


def step(exe, x):
    result = subprocess.run([exe, "--stream"], input=np.asarray(x, dtype=np.float64).tobytes(),
                            stdout=subprocess.PIPE, check=True)
    out = np.frombuffer(result.stdout, dtype=np.float64).reshape(len(x), 9)
    if not np.isfinite(out).all():
        raise ArithmeticError("non-finite output")
    return out


def random_cases(exe):
    """Independent Jacobian-free KVL test for edge steps and the stiff grid."""
    rng = np.random.default_rng(4367)
    x = np.empty((1024, 23))
    x[:, 0] = 1
    x[:, 1:7:2] = rng.uniform(0.001, 0.06, (len(x), 3))
    x[:, 2:8:2] = rng.uniform(0.03, 0.5, (len(x), 3))
    x[:256, 5:7] = 0
    x[:, 7] = np.exp(rng.uniform(np.log(1e-14), np.log(TS), len(x)))
    x[:, 8:] = rng.uniform(-2.0, 2.0, (len(x), 15))
    y = step(exe, x)
    old = x[:, 8:14].reshape(-1, 2, 3)
    r, l = x[:, 1:7:2], x[:, 2:8:2] / W
    # Eliminate the common series grid impedance in two loop equations.
    unit = np.eye(2)
    m = l[:, :2, None] * unit + l[:, 2, None, None]
    z = r[:, :2, None] * unit + r[:, 2, None, None]
    h = x[:, 7, None, None]
    v = x[:, 14:20].reshape(-1, 2, 3) - x[:, None, 20:]
    slope = np.linalg.solve(m + h * z / 2, v - z @ old)
    current = old + h * slope
    pcc = (x[:, 20:] + r[:, 2, None] * (old + 0.5 * h * slope).sum(axis=1)
           + l[:, 2, None] * slope.sum(axis=1))
    return {"samples": len(x), "stiff_grid": 256,
            "current_max_pu": float(np.max(np.abs(current.reshape(-1, 6) - y[:, :6]))),
            "pcc_max_pu": float(np.max(np.abs(y[:, 6:] - pcc)))}


def frequency(exe, out):
    """Recover discrete transfers from basis trials against full descriptor AC."""
    rows = []
    netlist = mna.parse_netlist(HERE / "pvess.cir")
    summary = {}
    points = np.unique(np.r_[np.geomspace(1, 5000, 201), 11.32, 38.68, 50, 61.32, 71.44, 121.44,
                             158.28, 171.44, 208.28, 258.28, 500, 1000])
    for tag, args in (("near", params(0.11, 0.05, 1.6)), ("B", params(0.15, 0.08, 1.5)),
                      ("sil", params(0.115, 0.05, 1.6))):
        d = mna.assemble_mna(netlist, {f"{what}{unit}": value
                            for unit, r, l in zip("BPG", args[::2], args[1::2] / W)
                            for what, value in (("R", r), ("L", l))})
        ix = [d.branch_indices["LB"], d.branch_indices["LP"], d.node_indices["PCC"]]
        ref = []
        for f in points:
            ac = np.linalg.solve(2j * np.pi * f * d.E - d.A, d.B)[ix]
            # Closed form by KCL at the voltage divider, independent of MNA.
            conductance = 1.0 / (args[::2] + 1j * f / 50 * args[1::2])
            pcc = conductance / conductance.sum()
            branch = conductance[:, None] * (np.eye(3) - pcc)
            compare = np.vstack([branch[:2], pcc])
            if np.max(abs(ac - compare)) > 5e-10:
                raise ArithmeticError("AC impedance and MNA disagree")
            ref.append(ac)
        ref = np.array(ref)
        for count in (1, 8, 16, 40):
            h = TS / count
            data = np.zeros((5, 23))
            data[:, 0] = 1
            data[:, 1:7] = args
            data[:, 7] = h
            data[:, 8::3] = np.eye(5)
            gain = step(exe, data)[:, ::3].T
            adc, bdc = gain[:2, :2], gain[:2, 2:]
            calc = []
            for f in points:
                half = np.exp(1j * np.pi * f * h)
                # Current sampled at cell boundary; input and voltage centered.
                i = np.linalg.solve(half**2 * np.eye(2) - adc, bdc * half)
                v = gain[2, :2] @ i / half + gain[2, 2:]
                calc.append(np.vstack([i, v]))
            calc = np.array(calc)
            ratio = calc / ref
            err_mag = np.abs(np.abs(ratio) - 1) * 100
            err_phase = np.abs(np.angle(ratio, deg=True))
            summary[f"{tag}_{count}"] = {
                "n_frequency": len(points), "n_channels": 9,
                "up_to_500Hz_max_percent": float(err_mag[points <= 500].max()),
                "up_to_500Hz_max_deg": float(err_phase[points <= 500].max()),
                "full_max_percent": float(err_mag.max()), "full_max_deg": float(err_phase.max())}
            for k, f in enumerate(points):
                for i, target in enumerate(["ib", "ip", "pcc"]):
                    for j, src in enumerate(["vb", "vp", "vg"]):
                        t = ref[k, i, j]
                        z = calc[k, i, j]
                        rows.append([tag, count, f, src, target, abs(t), np.angle(t, deg=True),
                                     abs(z), np.angle(z, deg=True), err_mag[k, i, j], err_phase[k, i, j]])
    with (out / "frequency.csv").open("w", encoding="utf-8", newline="") as fh:
        writer = csv.writer(fh)
        writer.writerow(["case", "substeps", "Hz", "source", "target", "mna_abs", "mna_deg",
                         "compiled_abs", "compiled_deg", "err_percent", "err_deg"])
        writer.writerows(rows)
    return summary


def multisine(exe, out):
    """Time-domain sweep, independent of the discrete basis method."""
    g = params(.115, .05, 1.6)
    rate = 160000
    # One second to settle, one period of the full multisine to measure.
    h = 1 / rate
    t = (np.arange(2 * rate) + 0.5) * h
    tones = np.array([11, 39, 50, 61, 71, 121, 158, 171, 208, 258, 500, 1000, 2000, 5000])
    wave = np.zeros(len(t))
    for k, f in enumerate(tones):
        wave += .002 * np.cos(2 * np.pi * f * t - np.pi * k * (k + 1) / len(tones))
    data = np.zeros((len(t), 23))
    data[0, 0] = 1
    data[:, 1:7] = g
    data[:, 7] = h
    half = np.exp(1j * np.pi * tones / rate)
    records = []
    for k, src in enumerate(("vb", "vp", "vg")):
        data[:, 14:] = 0
        data[:, 14 + 3 * k:17 + 3 * k] = wave[:, None] * np.array([1, -.5, -.5])
        response = step(exe, data)[-rate:, ::3]
        # Midpoint input and PCC samples; de-advance end currents by half a step.
        result = np.fft.rfft(response, axis=0)[tones] / np.fft.rfft(wave[-rate:])[tones, None]
        result[:, :2] /= half[:, None]
        for f, obs in zip(tones, result):
            y = 1 / (g[::2] + 1j * g[1::2] * f / 50)
            v = y[k] / y.sum()
            ref = np.array([y[0] * ((k == 0) - v), y[1] * ((k == 1) - v), v])
            for j, target in enumerate(("ib", "ip", "pcc")):
                r = obs[j] / ref[j]
                records.append([f, src, target, abs(ref[j]), np.angle(ref[j], deg=True),
                                abs(obs[j]), np.angle(obs[j], deg=True),
                                abs(abs(r) - 1) * 100, abs(np.angle(r, deg=True))])
    with (out / "multisine.csv").open("w", encoding="utf-8", newline="") as fh:
        writer = csv.writer(fh)
        writer.writerow(["Hz", "source", "target", "ref_abs", "ref_deg", "measured_abs",
                         "measured_deg", "err_percent", "err_deg"])
        writer.writerows(records)
    return {"physical_frequencies": len(tones), "n_channels": 9,
            "up_to_500Hz_max_percent": float(max(r[-2] for r in records if r[0] <= 500)),
            "up_to_500Hz_max_deg": float(max(r[-1] for r in records if r[0] <= 500)),
            "full_max_percent": float(max(r[-2] for r in records)),
            "full_max_deg": float(max(r[-1] for r in records))}


def profile(args):
    """Two independent continuous branch currents and a sinusoidal source."""
    r, l = args[::2], args[1::2] / W
    mass = np.diag(l[:2]) + l[2]
    drag = np.diag(r[:2]) + r[2]
    vals, basis = np.linalg.eig(-np.linalg.solve(mass, drag))
    return vals, basis, np.linalg.inv(basis) @ np.linalg.inv(mass), r, l


def closed_form(block, h, v, grid, state):
    """Exact propagation between edges, including continuous 50 Hz grid phase."""
    vals, basis, c, r, l = block
    h = h[:, None]
    decay = np.exp(h * vals)
    gain = np.expm1(h * vals) / vals
    # Exact forcing of each modal coordinate by a complex exponential.
    grid_rate = 1j * W
    response = ((np.expm1(h * vals) - np.expm1(h * grid_rate))
                / (vals - grid_rate))
    modal = np.linalg.solve(basis, state)
    drive = gain[:, :, None] * (c @ v)
    drive -= (response[:, :, None] * c.sum(axis=1)[None, :, None] * grid[:, None, :]).real
    currents = np.empty_like(v)
    for k, (f, u) in enumerate(zip(decay, drive)):
        modal = f[:, None] * modal + u
        currents[k] = modal
    return basis @ currents


def three_phase_run(exe, out, substeps):
    # Deliberately hold both open-loop commands fixed in dq; no controller
    # can mask a plant or PWM defect in this experiment.
    before = params(.115, .05, 2.5)
    after = params(.115, .05, 1.6)
    initial = np.array([.60, .85])[:, None] * PHASE.real
    start = -400
    stop = 800
    phasor = 1 + np.array([.60, .85]) * (before[:4:2] + 1j * before[1:4:2])
    source = 1 - 1.45 * (before[4] + 1j * before[5])
    segments = []
    for n in range(start, stop):
        cmd = (np.exp(1j * W * (n + .5) * TS) * phasor[:, None] * PHASE).real
        offset = (cmd.max(axis=1) + cmd.min(axis=1))[:, None] / 2
        duty = .5 + (cmd - offset) / VDC
        if not (np.all(duty > 0) and np.all(duty < 1)):
            raise AssertionError("overmodulation")
        edges = np.sort(np.r_[np.linspace(0, 1, substeps + 1), (.5 - .5 * duty).ravel(),
                               (.5 + .5 * duty).ravel()])
        count = np.diff(edges) > 1e-13
        dt = TS * np.diff(edges)[count]
        center = ((edges[:-1] + edges[1:]) * .5)[count]
        levels = (np.abs(2 * center[:, None, None] - 1) < duty) * VDC
        voltage = levels - levels.mean(axis=2, keepdims=True)
        packet = np.zeros((len(dt), 24))
        packet[:, 1:7] = before if n < 0 else after
        packet[:, 7] = dt
        packet[:, 14:20] = voltage.reshape(-1, 6)
        packet[:, 20:23] = (np.exp(1j * W * TS * (n + center[:, None])) * source * PHASE).real
        packet[:, 23] = (n + edges[1:][count]) * TS
        segments.append(packet)
    buf = np.concatenate(segments)
    buf[0, 0] = 1
    buf[0, 8:14] = initial.ravel()
    h = buf[:, 7]
    voltage = buf[:, 14:20].reshape(-1, 2, 3)
    t = buf[:, 23]
    first = t <= 0
    exact = np.empty_like(voltage)
    const = np.exp(1j * W * (t - h)[:, None]) * source * PHASE
    exact[first] = closed_form(profile(before), h[first], voltage[first], const[first], initial)
    exact[~first] = closed_form(profile(after), h[~first], voltage[~first], const[~first],
                                exact[first][-1])
    values = step(exe, buf[:, :23])
    currents = values[:, :6].reshape(-1, 2, 3)
    peak_error = np.abs(currents - exact).max()
    # Midpoint energy identity within each constant-parameter interval.
    current = np.concatenate([currents, -currents.sum(axis=1, keepdims=True)], axis=1)
    old = np.roll(current, 1, axis=0)
    old[0] = np.vstack([initial, -initial.sum(axis=0)])
    midpoint = (current + old) / 2
    loss = (midpoint**2 * buf[:, 1:7:2, None]).sum(axis=(1, 2))
    flux = ((current**2 - old**2) * (buf[:, 2:8:2, None] / (2 * W))).sum(axis=(1, 2))
    work = (midpoint * buf[:, 14:23].reshape(-1, 3, 3)).sum(axis=(1, 2))
    residue = np.abs(h * (work - loss) - flux)
    if substeps == 8:
        wave = np.column_stack([t - h, t, buf[:, 14:23:3], values[:, 6], currents[:, 0, 0],
                                currents[:, 1, 0], exact[:, 0, 0], exact[:, 1, 0],
                                currents.sum(axis=1)[:, 0], residue])
        np.savetxt(out / "waveform.csv", wave, delimiter=",", comments="",
                   header="t0,t1,vb_a,vp_a,vg_a,pcc_a,ib_a,ip_a,ref_ib_a,ref_ip_a,igrid_a,energy_residual")
    return {"substeps": substeps, "intervals": len(h), "current_max_error_pu": float(peak_error),
            "energy_abs_sum": float(residue.sum()),
            "phase_sum_current_max_pu": float(np.max(abs(currents.sum(axis=2)))),
            "phase_sum_pcc_max_pu": float(np.max(abs(values[:, 6:].sum(axis=1))))}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--exe", required=True, type=Path)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    exe = args.exe.resolve()
    out = args.out.resolve()
    out.mkdir(parents=True, exist_ok=True)
    subprocess.run([sys.executable, HERE / "generate.py", "--check"], check=True)
    subprocess.run([exe], check=True)
    checks = {"random": random_cases(exe), "frequency": frequency(exe, out),
              "multisine": multisine(exe, out),
              "waveform": [three_phase_run(exe, out, count) for count in (1, 4, 8, 16)]}
    success = (max(checks["random"]["current_max_pu"], checks["random"]["pcc_max_pu"]) < 1e-10 and
               all(d["up_to_500Hz_max_percent"] < .01 and d["up_to_500Hz_max_deg"] < .01
                   for k, d in checks["frequency"].items() if k.endswith("_8")) and
               checks["multisine"]["up_to_500Hz_max_percent"] < .01 and
               checks["multisine"]["up_to_500Hz_max_deg"] < .01 and
               checks["waveform"][2]["current_max_error_pu"] < 1e-5 and
               all(d["energy_abs_sum"] < 1e-10 and d["phase_sum_current_max_pu"] < 1e-10
                   and d["phase_sum_pcc_max_pu"] < 1e-10 for d in checks["waveform"]))
    checks["pass"] = success
    (out / "validation.json").write_text(json.dumps(checks, indent=2), encoding="utf-8")
    print(json.dumps(checks, indent=2))
    if not success:
        raise SystemExit("One or more plant checks failed")


if __name__ == "__main__":
    main()

