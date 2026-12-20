"""Both host front ends use the LC grid. Check legacy options and the control clock."""
import csv
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory


def check(exe, steps, root):
    def run(name, *args, ok=True):
        path = root / (name + ".csv")
        proc = subprocess.run([exe, "mode=fixed", "t=.005", f"out={path}", *args],
                              text=True, capture_output=True, cwd=root)
        if ok:
            if proc.returncode:
                raise RuntimeError(proc.stderr + proc.stdout)
            return path
        if not proc.returncode or path.exists() or "only LC" not in (proc.stderr + proc.stdout):
            raise AssertionError((exe, args, proc.returncode, proc.stderr))

    default = run("default")
    explicit = run("explicit", "lc=1", "pwm=1", "clamp=0", f"steps={steps}")
    if default.read_bytes() != explicit.read_bytes():
        raise AssertionError(f"unexpected LC/PWM defaults: {exe}")
    with default.open(newline="") as f:
        samples = [float(row["t"]) for row in csv.DictReader(f)]
    if len(samples) != 100 or any(abs(t-k/20000) > 1e-11 for k,t in enumerate(samples)):
        raise AssertionError(f"unexpected clock: {exe}")
    run("inductor", "lc=0", ok=False)
    run("clamped", "clamp=1", ok=False)


if __name__ == "__main__":
    for program, steps in zip(sys.argv[1:], (8, 50), strict=True):
        with TemporaryDirectory() as d:
            check(Path(program).resolve(), steps, Path(d))
