"""Generate identical 23-channel input tapes from v6 and compare open-loop firmware."""
import argparse
import csv
import hashlib
from pathlib import Path
import subprocess
import numpy as np

FS = 20000
LENGTH = {"main": 20000, "fault": 24000}
SIGNALS = ["vd", "vq", "bd", "bq", "pd", "pq", "gd", "gq", "gmd", "gmq", "vcd", "vcq"]


def read(path, keys):
    with path.open() as f:
        fields = f.readline().strip().split(",")
        return np.loadtxt(f, delimiter=",", usecols=[fields.index(k) for k in keys], ndmin=2)


def convert(path, target, n):
    x = read(path, ["t"] + SIGNALS)
    if len(x) != n or not np.allclose(x[:, 0], np.arange(n)/FS, atol=1e-11, rtol=0):
        raise ValueError("Expected a continuous 20 kHz recording")
    angle = 100*np.pi*x[:, 0]

    def abc(i):
        a, b = x[:, i]*np.cos(angle)-x[:, i+1]*np.sin(angle), x[:, i]*np.sin(angle)+x[:, i+1]*np.cos(angle)
        return np.column_stack((a, -.5*a+np.sqrt(.75)*b, -.5*a-np.sqrt(.75)*b))

    dc = np.full((n, 2), 800/(400*np.sqrt(2/3)))
    tape = np.column_stack([abc(i) for i in (1, 1, 3, 5, 7, 9, 11)]+[dc])
    if not np.isfinite(tape).all():
        raise ValueError("non-finite sample")
    tape.astype("<f8").tofile(target)


def compare(ref, device):
    keys = "t b_ud b_uq p_ud p_uq fire block b_limit p_limit frozen tvi b_zd b_zq db_a db_b db_c dp_a dp_b dp_c".split()
    a, b = read(ref, keys), read(device, keys)
    if a.shape != b.shape or not np.array_equal(a[:, 0], b[:, 0]) or not np.isfinite(b).all():
        raise ValueError("invalid replay result")
    def rel(j, k):
        x = a[:, j:k]
        return np.linalg.norm(x-b[:, j:k])/max(np.linalg.norm(x), 1e-20)
    return dict(steps=len(b), ess=rel(1, 3), pv=rel(3, 5), pwm=rel(13, 19),
                flags=np.count_nonzero(np.any(a[:, 5:9]!=b[:, 5:9], axis=1) |
                                       ((a[:, 9]==1)!=(b[:, 9]==1)) |
                                       ((a[:, 9]>0)!=(b[:, 9]>0)) |
                                       ((a[:, 10]>0)!=(b[:, 10]>0))),
                freeze_envelope_max=np.abs(a[:, 9]-b[:, 9]).max(), q_max=np.abs(a[:, 2]-b[:, 2]).max(), pi_max=np.abs(a[:, 11:13]-b[:, 11:13]).max())


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--exe", type=Path, required=True)
    p.add_argument("--waves", type=Path, required=True)
    p.add_argument("--root", type=Path, required=True)
    p.add_argument("--bind", help="physical board only, direct IPv4 adapter")
    p.add_argument("--float", action="store_true")
    adc = p.add_mutually_exclusive_group()
    adc.add_argument("--adc16", action="store_true")
    adc.add_argument("--adc32", action="store_true")
    args = p.parse_args()
    root = args.root.resolve()
    root.mkdir(exist_ok=True, parents=True)
    tag = ("board" if args.bind else "local") + ("32" if args.float else "64")
    results = []
    for key, n in LENGTH.items():
        tape = root/(key+".bin")
        ref = root/(key+"_local64.csv")
        if tag == "local64":
            convert(args.waves/f"precision_{key}.csv", tape, n)
        elif not ref.exists():
            raise ValueError("Run the local double reference first")
        out = root/f"{key}_{tag}.csv"
        cmd = [str(args.exe.resolve()), f"replay={tape}", "method=x", "damp=5", "threshold=2.15", "post=1.85",
               "plain=0", f"t={n/FS}", f"out={out}", f"timing={out.with_suffix('.timing.csv')}", "audit=1"]
        cmd.extend(["adc=16", "period=2500"] if args.adc16 else ["adc=32" if args.adc32 else "adc=0", "period=0"])
        if args.bind:
            cmd.extend(["transport=udp", f"bind={args.bind}"])
        subprocess.run(cmd, check=True)
        r = compare(ref, out)
        print(key, tag, r, flush=True)
        results.append(dict(key=key, precision=tag, tape_sha256=hashlib.sha256(tape.read_bytes()).hexdigest(), **r))
        with (root/f"{tag}.csv").open("w",newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(results[0]))
            w.writeheader()
            w.writerows(results)
        if r["flags"] or max(r["ess"],r["pv"]) >= (1e-4 if args.float else 1e-10):
            raise SystemExit("replay gate failed")


if __name__ == "__main__":
    main()
