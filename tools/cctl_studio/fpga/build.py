"""Generate an external Vivado project and gate releases on numerical and RTL tests."""

import argparse
from dataclasses import fields
import hashlib
import json
from pathlib import Path
import re
import runpy
import subprocess

import numpy as np

from .qualify import Geometry, prepare
from .check_release import files, verify_hex

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
CORE = ROOT / "vcore/TPU/gmp_tpu_matvec.sv"
BOARD = ROOT / "vcore/vctl/hardware/FINC_KU5P"
CASES = {"pvess": "pgs_pvess", "pmsm": "mcs_pmsm_nt", "pmsm_mna": "mcs_pmsm_nt"}


def fixture(name, steps):
    file = ROOT / "ctl/suite" / CASES[name] / "project/hil" / ("mna_case.py" if name=="pmsm_mna" else "case.py")
    return runpy.run_path(str(file))["build"](steps)


def render(name, values):
    text = (HERE / "templates" / (name + ".in")).read_text("utf-8")
    return re.sub(r"@([A-Z_]+)@", lambda match: str(values[match[1]]), text)


def save(path, text):
    path.write_text(text, encoding="utf-8", newline="\n")


def write_meta(out, report):
    save(out / "qualification.json", json.dumps(report, indent=2, allow_nan=False) + "\n")


def cpu_data(file, case):
    """Little-endian binary input for the portable, active-dimension CPU baseline."""
    b,n,c = case["matrices"].shape
    with file.open("wb") as stream:
        np.asarray([n,c-n,b,len(case["bank"])], dtype="<u4").tofile(stream)
        for name in ("matrices","inputs","initial","bank"):
            np.asarray(case[name], dtype="<u4" if name=="bank" else "<f8").tofile(stream)
        np.asarray(case["states"][1:], dtype="<f8").tofile(stream)


def qualify(out, case, g, limit):
    report, payload, expected, approx = prepare(case, g, limit)
    report["rtl_passed"] = False
    report["payload_sha256"] = hashlib.sha256(payload.tobytes()).hexdigest()
    report["oracle_sha256"] = hashlib.sha256(expected.tobytes()).hexdigest()
    write_meta(out, report)
    np.savez(out/"trace.npz", reference=case["states"], fixed=approx, bank=case["bank"])
    if not report["passed"]:
        raise ValueError("fixed-point error or clipping exceeds the release gate")
    for name, data in (("payload", payload), ("expected", expected)):
        data.tofile(out / (name + ".bin"))
        np.savetxt(out / (name + ".hex"), data.view("<u4").ravel(), fmt="%08x")
    cpu_data(out/"cpu.bin", case)
    values = {k.upper(): v for k,v in vars(g).items()}
    values.update(STEPS=report["steps"], WORDS=len(payload), BUDGET=int(case["dt"] * g.clock + 1e-8))
    if not 1 <= values["BUDGET"] < 2**32:
        raise ValueError("timestep outside the 32-bit deadline register")
    for file in ("gmp_hil_axi.sv", "tb_hil.sv"):
        save(out/file, render(file, values))
    return report


def simulate(out, report):
    verify_hex(out)
    sources = files(out)
    log = out / "simulation.log"
    with log.open("w", encoding="utf-8") as stream:
        for command in (["iverilog","-g2012","-s","tb_hil","-o","sim.vvp",str(CORE),"gmp_hil_axi.sv","tb_hil.sv"],
                        ["vvp","sim.vvp"]):
            subprocess.run(command, cwd=out, stdout=stream, stderr=subprocess.STDOUT, check=True, timeout=600)
    text = log.read_text(encoding="utf-8")
    if f"PASS {report['steps'] * report['geometry']['rows']} trace words" not in text:
        raise ValueError("RTL did not finish all samples")
    ticks, worst, late, load, core = map(int, re.search(r"PERF (\d+) (\d+) (\d+) (\d+) (\d+)", text).groups())
    verify_hex(out)
    if files(out) != sources:
        raise ValueError("design changed during simulation")
    report.update(rtl_passed=True, source_sha256=sources, simulation=dict(replays=2, ticks=ticks, worst_ticks=worst,
                  late=late, modeled_fetch_ticks=load, matvec_ticks=core,
                  step_ns=ticks*1e9 / (2*report["steps"]*report["geometry"]["clock"])))
    write_meta(out, report)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--vivado", type=Path, help="Vivado executable or batch file")
    parser.add_argument("--create-only", action="store_true", help="stop after project generation")
    parser.add_argument("case", choices=CASES)
    parser.add_argument("--out", type=Path, required=True, help="fresh directory outside GMP")
    parser.add_argument("--steps", type=int, default=8192)
    parser.add_argument("--limit", type=float, required=True, help="max error / peak, e.g. 0.001")
    for f in fields(Geometry):
        parser.add_argument("--"+f.name, type=int, default=f.default)
    args = parser.parse_args()
    g = Geometry(**{f.name:getattr(args,f.name) for f in fields(Geometry)})
    out = args.out.resolve()
    if out.is_relative_to(ROOT) or not 1 <= args.steps <= g.depth:
        parser.error("choose an external output directory and 1..depth steps")
    out.mkdir(parents=True, exist_ok=False)
    case = fixture(args.case, args.steps)
    report = qualify(out, case, g, args.limit)
    print("peak ratio", report["peak_ratio"], "saturation", report["saturation_count"], flush=True)
    simulate(out, report)
    print(report["simulation"])
    if args.vivado:
        import os
        import sys
        import tempfile
        tmp = tempfile.mkdtemp(dir=out, prefix="t")
        env = dict(os.environ, TMP=tmp, TEMP=tmp, GMP_PYTHON=sys.executable)
        subprocess.run([str(args.vivado.resolve()), "-mode", "batch", "-source", str(HERE/"project.tcl"),
                        "-tclargs", str(out), "create" if args.create_only else "build"],
                       cwd=out, env=env, check=True)


if __name__ == "__main__":
    main()
