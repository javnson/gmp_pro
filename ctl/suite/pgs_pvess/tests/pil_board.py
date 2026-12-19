"""Sequential 20 kHz virtual-time campaign. Never retry a live experiment."""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import numpy as np
from pil_campaign import CASES, SAMPLES, metric, save


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--exe", type=Path, required=True)
    p.add_argument("--images", type=Path, required=True)
    p.add_argument("--output", type=Path, required=True)
    p.add_argument("--bind", required=True)
    p.add_argument("--keys", nargs="+", choices=CASES, default=list(CASES))
    p.add_argument("--precision-mode", action="store_true", help="float32 ADC samples and unquantized duties")
    args = p.parse_args()
    images = sorted(args.images.glob("*/*.out"))
    if len(images) != 3:
        raise ValueError("supply a multi-core directory with three images")
    out = args.output.resolve()
    out.mkdir(parents=True, exist_ok=True)
    config = ["steps=50","edge_steps=1"]
    config += (["adc=32","period=0","plain=0"] if args.precision_mode else ["adc=16","period=2500","plain=1"])
    meta = dict(frequency=20000, transport="UDP", images={str(f):hashlib.sha256(f.read_bytes()).hexdigest()
                for f in images+[args.exe]}, bind=args.bind, options=config, finished=[], retries=0)
    summary = []
    for key in args.keys:
        path = out/f"{key}.csv"
        if path.exists():
            raise FileExistsError(path)
        cmd = [str(args.exe.resolve()), *CASES[key].split(), *config, f"out={key}.csv",
               f"timing={key}_timing.csv", "transport=udp", f"bind={args.bind}"]
        if key in ("g1_main_xd", "g4_05p15_coop"):
            cmd.extend([f"io={key}_io.csv", f"edges={key}_edges.csv", "rawstart=.39", "rawend=.51"])
        subprocess.run(cmd, check=True, cwd=out)
        m = metric(path,key)
        times = np.loadtxt(out/f"{key}_timing.csv",delimiter=",",skiprows=1)
        if not np.array_equal(times[:,0],np.arange(SAMPLES[key])) or np.any(times[:,1:]<=0):
            raise RuntimeError("missing steps or counter failure")
        for j,name in enumerate(["pv","ess","ipc_residual","total","rtt"],1):
            x = times[:,j] / (800. if j<5 else 1.)
            m.update({f"{name}_{q}_us":v for q,v in zip(("mean","p99","max"), (x.mean(),np.percentile(x,99),x.max()))})
        print(key,m["ticks"],m["Ipk"],m["ess_max_us"],flush=True)
        summary.append(m)
        save(out/"results.csv",summary)
        meta["finished"].append(key)
        (out/"metadata.json").write_text(json.dumps(meta,indent=2))
        if key.endswith("coop") and (m["Ipk"]>1.35 or m["angle_span"]>=2*np.pi):
            raise RuntimeError("cooperative protection gate")
        if m["ess_max_us"]>=25.:
            raise RuntimeError("investigate ESS cycle budget before continuing")


if __name__ == "__main__":
    main()
