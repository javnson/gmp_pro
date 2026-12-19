"""SIL contract tests. Peak values are subinterval bridge currents."""
import csv
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory

exe = Path(sys.argv[1]).resolve()
with TemporaryDirectory() as d:
    def run(options, ipc=False):
        path = Path(d) / "test.csv"
        args = [exe, "lc=1", "pwm=1", "diag=1", "out=test.csv", *options.split()]
        subprocess.run(args, cwd=d, check=True)
        if sys.platform == "win32" and ipc:
            expected = path.read_bytes()
            subprocess.run([*args, "ipc=1"], cwd=d, check=True)
            assert path.read_bytes() == expected
        with path.open() as f:
            return [dict((k, float(v)) for k,v in row.items()) for row in csv.DictReader(f)]

    common = "pre=2.5 post=1.85 threshold=2.15 method=x logstart=.39 "
    fault = run(common + "damp=5 sag=.5 jump=15 t=.86", True)
    assert max(max(u["peak_b"],u["peak_p"]) for u in fault) < 1.35
    assert max(u["tvi"] for u in fault)>0 and fault[-1]["frozen"]==0
    assert all(u["bp"]==u["add_d"]==u["add_q"]==0 for u in fault if u["frozen"]==1)
    fo = run(common+"damp=3 t=.63")
    fn = run(common+"damp=5 t=.63")
    assert fo == fn
    locked = run("pre=2.5 post=1.5 reverse=1 mode=timed trigger=.4034 damp=5 t=.8 logstart=.4", True)
    assert locked[-1]["block"]==1 and all(u["a"]==1 and not u["fire"] for u in locked)
    edge = run("method=latch damp=3 pre=2.5 post=1.85 event=.05 mode=timed trigger=.05 angle=5 de=.03 repeat=.22 t=.74", True)
    for k in [1000,5400,9800]:
        assert edge[k]["fire"]==1 and not edge[k-1]["fire"]
        assert all(edge[k][col]==edge[k-1][col] for col in ("b_rd","b_rq"))
        assert edge[k]["window"]==0
    for opt in ["dual=1 kv=2 kiv=3200", "hdc=.025 fdc=15", "ratio=2", "dead=1.5 bits=12", "xr=3 ib=-.6"]:
        test = run(common + "damp=3 t=.64 "+opt, True)
        assert test[-1]["fire"]==1 and test[-1]["a"]==1
        assert abs(test[-1]["vdc_p"]-1)<.05
    for opt in ["damp=5 protect=1","dual=2 method=latch","repeat=.1","hdc=.001","bits=5","protect=3"]:
        assert subprocess.run([exe, "lc=1", *opt.split()], cwd=d, capture_output=True).returncode!=0

