"""Direct drive of the compiled LC plant against continuous circuit solutions."""
from dataclasses import replace
from pathlib import Path
import argparse
import csv
import json
import subprocess
import sys

import numpy as np

sys.dont_write_bytecode = True
ROOT = Path(__file__).resolve().parents[4]
HERE = ROOT / "ctl/suite/pgs_pvess/project/cctl/hw"
sys.path.insert(0, str(ROOT / "tools" / "cctl_studio" / "mna_solver"))
import mna_solver as mna  # noqa: E402


W = 2 * np.pi * 50
TS = 1 / 20_000
DC = 800 / (400 * np.sqrt(2 / 3))
ABC = np.exp(-2j * np.pi * np.arange(3) / 3)
TRIP = (2.5, 1.85)


def network(scr, rc):
    xg = 0.5 / scr / np.sqrt(1.01)
    return np.array([0.01, 0.115, 0.01, 0.05, 0.1 * xg, xg, 0.06, rc])


def compiled(exe, x):
    result = subprocess.run([exe, "--stream"], input=x.astype(np.float64, copy=False).tobytes(),
                            stdout=subprocess.PIPE, check=True)
    y = np.frombuffer(result.stdout, dtype=np.float64).reshape(len(x), 15)
    if not np.isfinite(y).all():
        raise ArithmeticError("non-finite output")
    return y


def basis(exe, args, h):
    x = np.zeros((7, 31))
    x[:, 0] = 1
    x[:, 1:9] = args
    x[:, 9] = h
    x[:, 10::3] = np.eye(7)
    return compiled(exe, x)[:, ::3].T


def circuit(args):
    rb, xb, rp, xp, rg, xg, bc, rc = args
    # x = [iB, iP, ig, vC], u = [vB, vP, eg].
    pcc = np.array([rc, rc, -rc, 1.0])
    a = np.array([[-rb, 0, 0, 0], [0, -rp, 0, 0], [0, 0, -rg, 0], [1, 1, -1, 0]])
    a += np.outer([-1, -1, 1, 0], pcc)
    b = np.diag([1, 1, -1, 0])[:, :3]
    inv = W / np.array([xb, xp, xg, bc])[:, None]
    return a * inv, b * inv, pcc


def descriptor(args, frequencies):
    net = mna.parse_netlist(HERE / "pvess_lc.cir")
    rb, xb, rp, xp, rg, xg, bc, rc = args
    if rc == 0:
        # Use a true short in numerical MNA. Its ideal 0-V branch becomes
        # an extra input with zero amplitude in all tests.
        net.elements = [replace(e, name="VSHORT", kind="V", value_text="0")
                        if e.name == "RC" else e for e in net.elements]
    d = mna.assemble_mna(net, dict(RB=rb, LB=xb / W, RP=rp, LP=xp / W, RG=rg,
                                   LG=xg / W, CF=bc / W, RC=rc))
    ix = [d.branch_indices[k] for k in ("LB", "LP", "LG")] + [d.node_indices[k] for k in ("CAP", "PCC")]
    u = d.B[:, [d.input_names.index(k) for k in ("VB", "VP", "VG")]]
    return np.array([np.linalg.solve(2j * np.pi * f * d.E - d.A, u)[ix] for f in frequencies])


def physical_branches(args, freq):
    """Two independent identical RC stars on the same PCC, per phase."""
    rb, xb, rp, xp, rg, xg, bc, rc = args
    s = 2j * np.pi * freq[:, None]
    y = 1 / (np.array([rb, rp, rg]) + s * np.array([xb, xp, xg]) / W)
    z_capacitor = 1 / (s * (.5 * bc / W))
    shunt = 1 / (2 * rc + z_capacitor)
    pcc = y / (y.sum(axis=1, keepdims=True) + shunt + shunt)
    currents = y[:, :, None] * (np.eye(3) - pcc[:, None])
    currents[:, 2] *= -1
    capacitor = pcc * shunt * z_capacitor
    return np.concatenate((currents, capacitor[:, None], pcc[:, None]), axis=1)


def resonances(out):
    f = np.arange(8200, 13451) / 10
    rows = []
    for scr in TRIP:
        for rc in (0., .05, .1, .2):
            args = network(scr, rc)
            a, _, _ = circuit(args)
            poles = np.linalg.eigvals(a)
            s = poles[poles.imag.argmax()]
            h = abs(physical_branches(args, f)[:, 1, 0])
            k = h.argmax()
            rows.append([scr, args[5], rc, s.real, s.imag, s.imag / (2 * np.pi),
                         -s.real / abs(s), f[k], h[k], 20 * np.log10(h[k])])
    with (out / "lc_modes.csv").open("w", newline="", encoding="utf-8") as fh:
        writer = csv.writer(fh)
        writer.writerow(["scr", "xg", "rc", "pole_re", "pole_im", "fd_Hz", "damping",
                         "peak_ip_vb_Hz", "peak_ip_vb", "peak_ip_vb_dB"])
        writer.writerows(rows)


def frequency(exe, out, fine=False):
    lines, stats = [], []
    # Dense near the LC peak even when the resistor is absent.
    freq = np.unique(np.r_[np.geomspace(1, 5000, 241), np.arange(970, 1310.01, .25),
                            50, 70, 110, 120, 170, 210, 500, 1000, 2000, 5000])
    for rc in (0.0, .05, .1, .2):
        args = network(TRIP[1], rc)
        a, b, pcc = circuit(args)
        cont = np.linalg.eigvals(a)
        mode = cont[cont.imag.argmax()]
        truth = descriptor(args, freq)
        cont_tf = np.array([np.linalg.solve(2j * np.pi * f * np.eye(4) - a, b) for f in freq])
        cont_tf = np.concatenate([cont_tf, (pcc @ cont_tf)[:, None, :]], axis=1)
        rel = np.max(abs(cont_tf / truth - 1))
        separate = np.max(abs(physical_branches(args, freq) / truth - 1))
        if max(rel, separate) > 1e-8:
            raise ArithmeticError(f"MNA, double shunts and KVL disagree: {rel:.2e}, {separate:.2e}")
        for n in (1, 8, 16, 40) + ((50, 100) if fine else ()):
            h = TS / n
            m = basis(exe, args, h)
            f, g = m[:4, :4], m[:4, 4:]
            es = np.log(np.linalg.eigvals(f).astype(complex)) / h
            dmode = es[es.imag.argmax()]
            half = np.exp(1j * np.pi * freq[:, None, None] * h)
            # State outputs are observed at interval boundaries; vPCC at the midpoint.
            state = np.linalg.solve(half ** 2 * np.eye(4) - f, half * g)
            v = m[4:5, :4] @ state / half + m[4:5, 4:]
            resp = np.concatenate([state, v], axis=1)
            ratio = resp / truth
            magnitude = np.max(abs(abs(ratio) - 1), axis=(1, 2)) * 100
            phase = np.max(abs(np.angle(ratio, deg=True)), axis=(1, 2))
            stats.append(dict(rc=rc, n=n, mode_hz=float(mode.imag / (2 * np.pi)),
                              damping=float(-mode.real / abs(mode)), n_frequency=len(freq),
                              measured_hz=float(dmode.imag / (2 * np.pi)),
                              descriptor_error=float(rel), shunt_error=float(separate),
                              **{f"{s}_{k}": float(z[freq <= k].max())
                                 for z, s in ((magnitude, "mag_percent"), (phase, "deg"))
                                 for k in (500, 1500, 5000)}))
            for hz, target, obs, m0, f0 in zip(freq, truth[:, 1, 0], resp[:, 1, 0], magnitude, phase):
                lines.append([rc, n, hz, abs(target), np.angle(target, deg=True), abs(obs),
                              np.angle(obs, deg=True), m0, f0])
    with (out / "lc_frequency.csv").open("w", newline="", encoding="utf-8") as fh:
        writer = csv.writer(fh)
        writer.writerow(["rc", "substeps", "Hz", "ip_vb_abs", "ip_vb_deg", "compiled_abs",
                         "compiled_deg", "max15_percent", "max15_deg"])
        writer.writerows(lines)
    return stats


def multisine(exe, out):
    """Drive the compiled solver for two seconds per independent source."""
    freqs = np.array([11, 39, 50, 61, 71, 110, 120, 158, 171, 208, 258, 500,
                      1000, 1100, 1150, 1160, 1170, 1200, 1250, 1500, 2000, 5000])
    args = network(TRIP[1], .1)
    truth = descriptor(args, freqs)
    rate = 160000
    t = (np.arange(2 * rate) + .5) / rate
    wave = np.zeros_like(t)
    for k, f in enumerate(freqs):
        wave += .002 * np.cos(2 * np.pi * t * f - np.pi * k * (k + 1) / len(freqs))
    x = np.zeros((len(t), 31))
    x[0, 0] = 1
    x[:, 1:9] = args
    x[:, 9] = 1 / rate
    z = np.empty_like(truth)
    for j in range(3):
        x[:, 22:] = 0.
        x[:, 22 + 3 * j:25 + 3 * j] = np.outer(wave, [1., -.5, -.5])
        response = compiled(exe, x)[-rate:, ::3]
        y = np.fft.rfft(response, axis=0)[freqs] / np.fft.rfft(wave[-rate:])[freqs, None]
        y[:, :4] /= np.exp(1j * np.pi * freqs[:, None] / rate)
        z[:, :, j] = y
    ratio = z / truth
    mag = abs(abs(ratio) - 1) * 100
    ph = abs(np.angle(ratio, deg=True))
    with (out / "lc_multisine.csv").open("w", newline="", encoding="utf-8") as fh:
        writer = csv.writer(fh)
        writer.writerow(["Hz", "input", "output", "reference_abs", "reference_deg",
                         "measured_abs", "measured_deg", "error_percent", "error_deg"])
        for k, f in enumerate(freqs):
            for j, src in enumerate(["vb", "vp", "vg"]):
                for i, sig in enumerate(["ib", "ip", "ig", "vc", "pcc"]):
                    item, ref = z[k, i, j], truth[k, i, j]
                    writer.writerow([f, src, sig, abs(ref), np.angle(ref, deg=True), abs(item),
                                     np.angle(item, deg=True), mag[k, i, j], ph[k, i, j]])
    return {f"{tag}_{k}": float(err[freqs <= k].max())
            for err, tag in ((mag, "mag_percent"), (ph, "deg")) for k in (500, 1500, 5000)}


def exact(args, init, h, cmd, grid):
    """Exact interval states under two held bridge levels and a sinusoidal grid."""
    a, b, _ = circuit(args)
    vals, basis_matrix = np.linalg.eig(a)
    drive = np.linalg.solve(basis_matrix, b)
    state = np.linalg.solve(basis_matrix, init)
    z = np.expm1(h[:, None] * vals)
    constant = (z / vals)[:, :, None] * (drive[:, :2] @ cmd)
    # The grid input is real. Decompose its positive/negative rotating terms
    # before projection, since the modal basis can be complex.
    for sgn, phasor in [(1, grid), (-1, grid.conj())]:
        s = 1j * W * sgn
        vec = (z - np.expm1(h[:, None] * s)) / (vals - s)
        constant += .5 * (vec * drive[:, 2])[:, :, None] * phasor[:, None, :]
    states = np.empty_like(constant)
    for k, (d, u) in enumerate(zip(z + 1, constant)):
        state = d[:, None] * state + u
        states[k] = state
    x = basis_matrix @ states
    if abs(x.imag).max() > 1e-9:
        raise ArithmeticError("Complex remainder")
    return x.real


def transient(exe, out, rc, n):
    pre, post = [network(scr, rc) for scr in TRIP]
    bc = pre[6]
    vc = 1 / (1 + 1j * bc * rc)
    ig = 1.45 - 1j * bc * vc
    source = 1 - complex(pre[4], pre[5]) * ig
    current = np.array([.60, .85])
    init = (np.array([*current, ig, vc])[:, None] * ABC).real
    phasor = 1 + current * (pre[:4:2] + 1j * pre[1:4:2])
    packets = []
    for k in range(-400, 800):
        cmd = (np.exp(1j * W * (k + .5) * TS) * phasor[:, None] * ABC).real
        common = .5 * (cmd.max(axis=1) + cmd.min(axis=1))
        duty = .5 + (cmd - common[:, None]) / DC
        if duty.min() < 0 or duty.max() > 1:
            raise ArithmeticError("Overmodulation")
        edges = np.sort(np.r_[np.linspace(0, 1, n + 1), (.5 - .5 * duty).ravel(),
                               (.5 + .5 * duty).ravel()])
        keep = np.diff(edges) > 1e-13
        centers = ((edges[:-1] + edges[1:]) / 2)[keep]
        levels = (np.abs(2 * centers[:, None, None] - 1) < duty) * DC
        voltage = levels - levels.mean(axis=2, keepdims=True)
        block = np.zeros((len(centers), 32))
        block[:, 1:9] = pre if k < 0 else post
        block[:, 9] = TS * np.diff(edges)[keep]
        block[:, 22:28] = voltage.reshape(-1, 6)
        block[:, 28:31] = (np.exp(1j * W * TS * (k + centers[:, None])) * source * ABC).real
        block[:, 31] = (k + edges[1:][keep]) * TS
        packets.append(block)
    x = np.concatenate(packets)
    x[0, 0] = 1
    x[0, 10:22] = init.ravel()
    h = x[:, 9]
    t = x[:, 31]
    sel = t <= 0
    cmd = x[:, 22:28].reshape(-1, 2, 3)
    # Two analytic half-intervals give an independent midpoint PCC sample.
    half = np.repeat(h / 2, 2)
    start = np.column_stack((t - h, t - h / 2)).ravel()
    grid = np.exp(1j * W * start[:, None]) * source * ABC
    drive = np.repeat(cmd, 2, axis=0)
    cut = 2 * int(sel.sum())
    trajectory = np.empty((2 * len(t), 4, 3))
    trajectory[:cut] = exact(pre, init, half[:cut], drive[:cut], grid[:cut])
    trajectory[cut:] = exact(post, trajectory[cut - 1], half[cut:], drive[cut:], grid[cut:])
    ref = trajectory[1::2]
    pcc_ref = circuit(pre)[2] @ trajectory[::2]
    y = compiled(exe, x[:, :31])
    new = y[:, :12].reshape(-1, 4, 3)
    old = np.roll(new, 1, axis=0)
    old[0] = init
    m = .5 * (new + old)
    ic = m[:, 0] + m[:, 1] - m[:, 2]
    res_pcc = abs(y[:, 12:] - m[:, 3] - rc * ic)
    weight = x[:, [2, 4, 6, 7], None] / W
    energy = np.sum((new - old) * weight * m, axis=(1, 2))
    work = np.sum(cmd * m[:, :2], axis=(1, 2)) - np.sum(x[:, 28:31] * m[:, 2], axis=1)
    loss = (np.sum(x[:, 1:7:2, None] * m[:, :3] ** 2, axis=(1, 2))
            + rc * np.sum(ic**2, axis=1))
    err = abs(energy - h * (work - loss))
    if n == 8:
        wave = np.column_stack([t - h, t, x[:, 22:31:3], new[:, :, 0], y[:, 12], ic[:, 0],
                                ref[:, :, 0], err, pcc_ref[:, 0]])
        np.savetxt(out / f"lc_wave_{rc:g}.csv", wave, delimiter=",", comments="",
                   header="t0,t1,vb,vp,eg,ib,ip,ig,vc,pcc,ic,ref_ib,ref_ip,ref_ig,ref_vc,residual,ref_pcc")
    return dict(rc=rc, n=n, intervals=len(t),
                err_i=float(abs(new[:, :3] - ref[:, :3]).max()),
                err_vc=float(abs(new[:, 3] - ref[:, 3]).max()),
                err_pcc=float(abs(y[:, 12:] - pcc_ref).max()),
                err_pcc_kvl=float(res_pcc.max()), energy_abs_sum=float(err.sum()),
                err_phase_sum=float(abs(new.sum(axis=2)).max()))


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--exe", type=Path, required=True)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--fine", action="store_true",
                    help="Also check 1 us and 0.5 us substeps against exact MNA and PWM trajectories")
    options = ap.parse_args()
    exe = options.exe.resolve()
    out = options.out.resolve()
    out.mkdir(parents=True, exist_ok=True)
    subprocess.run([sys.executable, HERE / "generate_lc.py", "--check"], check=True)
    subprocess.run([exe], check=True)
    resonances(out)
    tests = {"frequency": frequency(exe, out, options.fine), "multisine": multisine(exe, out),
             "waveform": [transient(exe, out, rc, n)
                          for rc in (0., .1) for n in (1, 4, 8, 16, 40) + ((50, 100) if options.fine else ())]}
    (out / "lc_validation.json").write_text(json.dumps(tests, indent=2), encoding="utf-8")
    for category, rows in tests.items():
        print(category)
        if category == "multisine":
            print(rows)
        else:
            for row in rows:
                print(" ".join(f"{k}={v:.5g}" for k, v in row.items()))
    if not all(r["energy_abs_sum"] < 1e-10 and r["err_phase_sum"] < 1e-10 and
               r["err_pcc_kvl"] < 1e-10 for r in tests["waveform"]):
        raise ArithmeticError("LC branch identity failed")
    if not all(max(r["err_i"], r["err_vc"], r["err_pcc"]) < 3e-4
               for r in tests["waveform"] if r["n"] >= 8):
        raise ArithmeticError("PWM trajectory differs from the piecewise solution")
    if not all(r["mag_percent_1500"] < .25 and r["deg_1500"] < .15
               for r in [tests["multisine"],
                         *(row for row in tests["frequency"] if row["rc"] == .1 and row["n"] == 8)]):
        raise ArithmeticError("Frequency error above threshold at nominal damping")


if __name__ == "__main__":
    main()
