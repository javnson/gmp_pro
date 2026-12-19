"""PVESS 20 kHz LC comparison. This runner never sends requests to hardware.

Use "plan" to export SOP keys and batch files to an external directory.
"run" runs the host variants and "analyze" can also read captured board traces.
The latter expects <root>/<variant>/<key>.csv and preserves all raw data.
"""
from pathlib import Path
import argparse
import csv
import hashlib
import subprocess

FS = 20000
PRIMARY = "pre=2.5 post=1.85 mode=auto threshold=2.15"
BACK = "pre=1.85 post=2.5 mode=auto threshold=2.15 reverse=1"
TIMED = "mode=timed trigger=.4034"
LONG = f"pre=1.76940639269 post=1.55 reverse=1 {TIMED}"
WEAK = f"pre=2.5 post=1.5 reverse=1 {TIMED}"
FOCUS = f"pre=3.125 post=2.5 fb=500 fp=235 rv=.025 xv=.05 {TIMED}"
AFFINE = "pre=2.85 post=2.35 mode=auto threshold=2.60 fb=600 fp=235 rv=.025 xv=.065"
NOISE = f"pre=4 post=4 noise=.002 seed=42 {TIMED}"
ENDPOINT = "pre=2.5 post=2.5 method=x mode=fixed damp=5"
FAULT = f"{PRIMARY} fault=.45 clear=.49 method=x"

# Durations follow the execution SOP. The older paper logs used different
# start/stop times in some cases. Re-run the baseline using these same rows.
_MATRIX = [
    ("ep_fix", "", .6, ENDPOINT + " a=0"),
    ("ep_fix_gfm", "", .6, ENDPOINT + " a=1"),
    ("g1_main_x", "base_f_X", 1, PRIMARY + " method=x"),
    ("g1_main_xd", "base_f_XD", 1, PRIMARY + " method=x damp=3"),
    ("g1_main_yd", "base_f_YD", 1, PRIMARY + " method=y damp=3"),
    ("g1_main_l", "base_f_L", 1, PRIMARY + " method=latch"),
    ("g0_y235", "auto_0_Y", 1, AFFINE + " method=y"),
    ("g0_y235_d", "auto_0_YD", 1, AFFINE + " method=y damp=3"),
    ("g2_back_yd", "base_r_YD", 1, BACK + " method=y damp=3"),
    ("g2_back_l", "base_r_L", 1, BACK + " method=latch"),
    ("g2_155_yd", "long_YD_1.55", 4, LONG + " method=y damp=3"),
    ("g2_155_l", "long_L_1.55", 4, LONG + " method=latch"),
    ("g3_focus_y", "focus0_step_y", 1, FOCUS + " method=y"),
    ("g3_focus_yd", "focus0_step_yd", 1, FOCUS + " method=y damp=3"),
    ("g5_150_force", "prot_weak_3", 4, WEAK + " method=x damp=3"),
    ("g5_150_lock", "prot_weak_5", 4, WEAK + " method=x damp=5"),
    ("g6_noise_on", "noise_noise_0.002_Always", 1, NOISE + " method=x damp=1"),
    ("g6_noise_xd", "noise_noise_0.002_XD", 1, NOISE + " method=x damp=3"),
    ("g4_05p15_old", "flt_margin_6", 1.2, FAULT + " sag=.5 jump=15 damp=3"),
    ("g4_05p15_coop", "flt_full_6", 1.2, FAULT + " sag=.5 jump=15 damp=5"),
    ("g4_03p30_old", "flt_margin_3", 1.2, FAULT + " sag=.3 jump=30 damp=3"),
    ("g4_03p30_coop", "flt_full_3", 1.2, FAULT + " sag=.3 jump=30 damp=5"),
]
CASES = {k: f"lc=1 pwm=1 diag=1 logstart=0 t={t} {args}" for k, _, t, args in _MATRIX}
LEGACY = {k: name for k, name, _, _ in _MATRIX}
SAMPLES = {k: round(t * FS) for k, _, t, _ in _MATRIX}
VARIANTS = {
    "base8": "steps=8",
    "mna8": "steps=8 transport=local adc=0 period=0 plain=0",
    "mna50": "steps=50 transport=local adc=0 period=0 plain=0",
    "adc32": "steps=50 transport=local adc=32 period=0 plain=0",
    "standard": "steps=50 transport=local adc=16 period=2500 plain=1",
    "adc16": "steps=50 transport=local adc=16 period=0 plain=0",
    "plain50": "steps=50 transport=local adc=0 period=0 plain=1",
    "period50": "steps=50 transport=local adc=0 period=2500 plain=0",
    "mna100": "steps=100 transport=local adc=0 period=0 plain=0",
}
DEFAULT = ["base8", "mna8", "mna50", "adc32", "standard"]


def save(path, rows):
    with path.open("w", newline="", encoding="utf8") as f:
        w = csv.DictWriter(f, list(rows[0]))
        w.writeheader()
        w.writerows(rows)


def plan(root, variants, keys):
    root.mkdir(parents=True, exist_ok=True)
    save(root / "cases.csv", [dict(key=k, legacy=LEGACY[k], options=args) for k, args in CASES.items()])
    for variant in variants:
        folder = root / variant
        folder.mkdir(exist_ok=True)
        lines = [f"out={k}.csv {CASES[k]} {VARIANTS[variant]}\n" for k in keys]
        (folder / "batch.txt").write_text("".join(lines), encoding="ascii")


def run(root, args):
    plan(root, args.variants, args.keys)
    for variant in args.variants:
        folder = root / variant
        exe = args.baseline if variant == "base8" else args.exe
        if not exe or not exe.is_file():
            raise FileNotFoundError(f"{variant} requires {'--baseline' if variant == 'base8' else '--exe'}")
        exe = exe.resolve()
        (folder / "binary.sha256").write_text(
            f"{hashlib.sha256(exe.read_bytes()).hexdigest()}  {exe.name}\n", encoding="ascii")
        print("Running", variant, flush=True)
        with (folder / "run.log").open("wb") as log:
            subprocess.run([str(exe), "batch=batch.txt", f"jobs={args.jobs}"], cwd=folder, check=True,
                           stdout=log, stderr=subprocess.STDOUT)


def metric(path, key):
    """Match the paper's windows on a complete, uniform 20 kHz trace."""
    import numpy as np
    from scipy.signal import butter, sosfiltfilt, stft

    cols = ("t p_P peak_b peak_p fire block a b_angle p_angle b_limit p_limit"
            " frozen tvi add_d add_q").split()
    with Path(path).open(encoding="utf-8-sig") as f:
        hdr = f.readline().strip().split(",")
        if "clip" in hdr:
            cols.append("clip")
        values = np.loadtxt(f, delimiter=",", usecols=[hdr.index(c) for c in cols], ndmin=2)
    if len(values) != SAMPLES[key] or not np.isfinite(values).all():
        raise ValueError(f"Wrong sample count or nonfinite value in {path}")
    x = dict(zip(cols, values.T))
    t, p = x["t"], x["p_P"]
    if np.max(abs(t - np.arange(len(t)) / FS)) > 1e-9:
        raise ValueError(f"Nonuniform or missing ticks in {path}")
    osc = (t >= .43) & (t <= .6)
    full = (t >= .4) & (t <= .8)
    tail = t >= t[-1] - .12
    rms = lambda v: float(np.sqrt(np.mean(v ** 2)))
    sos = butter(4, [55, 230], btype="bandpass", fs=FS, output="sos")
    band = sosfiltfilt(sos, p)
    # 40 ms Hann windows every 1 ms. Crop on a hop boundary with a margin
    # larger than half a window to avoid allocating a 4 s x 5001-bin STFT.
    start = round(.4 * FS)
    f, tc, z = stft(p[start:round(.63 * FS)], FS, nperseg=800, noverlap=780,
                    nfft=10000, window="hann", detrend="linear")
    tc += start / FS
    mask = (f >= 54) & (f <= 232)
    f = f[mask]
    w = np.where((tc >= .43 - 1e-8) & (tc <= .60 + 1e-8), 2 * abs(z[mask]), 0)
    i, j = np.unravel_index(w.argmax(), w.shape)
    hz = f[i]
    edge = int(i == 0 or i == len(f)-1)
    if not edge:
        a, b, c = np.log(w[i-1:i+2, j] + 1e-15)
        hz += np.clip((c - a) / (2*b - a - c + 1e-20), -2, 2)
    fire = np.flatnonzero(x["fire"])
    delay = int(fire[0] - round(.4 * FS)) if fire.size else None
    peak = np.maximum(x["peak_b"], x["peak_p"])
    limits = np.flatnonzero((x["b_limit"] != 0) | (x["p_limit"] != 0))
    angle = x["b_angle"] - x["p_angle"]
    add = np.hypot(x["add_d"], x["add_q"])
    return dict(key=key, legacy=LEGACY[key], ticks=len(t), pp=np.ptp(p[osc]), full=np.ptp(p[full]),
                rms=rms(band[osc]), freq=hz, freq_edge=edge, t_peak=tc[j], Ipk=np.max(peak[t >= .4]),
                N=delay, tail=np.ptp(p[tail]), add=rms(add[tail]), max_add=np.max(add),
                nblock=np.count_nonzero(x["block"]), end_block=int(x["block"][-1]), end_a=x["a"][-1],
                limited=len(limits), first_limit_s=t[limits[0]] if len(limits) else None,
                nfreeze=np.count_nonzero(x["frozen"] > 0), ntvi=np.count_nonzero(x["tvi"] > 0),
                max_abs_angle=np.max(abs(angle)), angle_span=np.ptp(angle),
                clip_ticks=np.count_nonzero(x["clip"]) if "clip" in x else None)


def delta(ref, test):
    result = dict(key=ref["key"], ref=ref["variant"], test=test["variant"])
    result["fire_diff"] = (test["N"] - ref["N"] if ref["N"] is not None and test["N"] is not None else None)
    result["trigger_mismatch"] = int((ref["N"] is None) != (test["N"] is None))
    result["block_mismatch"] = int((ref["nblock"] > 0) != (test["nblock"] > 0) or
                                   ref["end_block"] != test["end_block"] or ref["end_a"] != test["end_a"])
    result["freq_edge"] = int(ref["freq_edge"] or test["freq_edge"])
    result["freq_Hz"] = test["freq"] - ref["freq"]
    for name in ("pp", "full", "rms", "Ipk", "tail", "add"):
        diff = test[name] - ref[name]
        result[name + "_delta"] = diff
        # Keep the absolute error even when relative errors are ill-conditioned.
        result[name + "_pct"] = 100 * diff / ref[name] if ref[name] != 0 else None
    return result


def analyze(root, variants, keys, dest):
    dest.mkdir(parents=True, exist_ok=True)
    records = {}
    for v in variants:
        print("Analyzing", v, flush=True)
        records[v] = {k: dict(variant=v, **metric(root / v / (k + ".csv"), k)) for k in keys}
        save(dest / (v + "_metrics.csv"), list(records[v].values()))
    save(dest / "metrics.csv", [row for group in records.values() for row in group.values()])
    differences = []
    for ref in dict.fromkeys([variants[0], "mna50"]):
        if ref not in records:
            continue
        for v in variants:
            if ref != v:
                differences.extend(delta(records[ref][k], records[v][k]) for k in keys)
    if differences:
        save(dest / "differences.csv", differences)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("action", choices=["plan", "run", "analyze"])
    p.add_argument("--root", required=True, type=Path, help="External root folder for traces and logs")
    p.add_argument("--variants", nargs="+", default=DEFAULT, help="Names of subfolders. First is the reference")
    p.add_argument("--keys", nargs="+", choices=list(CASES), default=list(CASES))
    p.add_argument("--dest", type=Path, help="Summary directory for analyze (default: root)")
    p.add_argument("--exe", type=Path, help="pvess_cctl executable")
    p.add_argument("--baseline", type=Path, help="Legacy pvess_sil executable for base8")
    p.add_argument("--jobs", type=int, default=4)
    args = p.parse_args()
    if args.jobs < 1 or len(set(args.variants)) != len(args.variants) or len(set(args.keys)) != len(args.keys):
        p.error("Specify positive jobs and unique variants/keys")
    if any(Path(v).name != v or v in ("", ".", "..") for v in args.variants):
        p.error("Variant names must be individual folder names")
    if args.action == "analyze":
        analyze(args.root, args.variants, args.keys, args.dest or args.root)
    elif not set(args.variants).issubset(VARIANTS):
        p.error("Local variants: " + ", ".join(VARIANTS))
    elif args.action == "plan":
        plan(args.root, args.variants, args.keys)
    else:
        run(args.root, args)


if __name__ == "__main__":
    main()

