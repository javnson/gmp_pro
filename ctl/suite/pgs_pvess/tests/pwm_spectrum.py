"""Compare frozen PWM replay on an equal FFT grid and preserve the native 1 ns spectrum."""
import argparse
from pathlib import Path
import csv
import subprocess
import numpy as np
from scipy.fft import rfft


def write(path, rows):
    with path.open("w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)


def spectra(x):
    # Coherent 400-carrier rectangular record. Single-sided complex amplitudes.
    # Retain DC to 500 kHz inclusive. Account for samples at bin midpoints.
    n = len(x)
    fft = np.stack([rfft(v, workers=1)[:10001].copy() for v in x.T], axis=1)
    fft *= (2/n)*np.exp(-1j*np.pi*np.arange(len(fft))/n)[:, None]
    fft[0] *= .5
    return fft


def check_pwm(root, tape, native, common, edges):
    bins = np.unique(np.r_[1,300:501,700:901])
    phase = np.exp(-2j*np.pi*(bins[:,None]/400)*(np.arange(400)+.5))
    exact = np.column_stack([(2/400)*(phase*(w*np.sinc((bins[:,None]/400)*w))).sum(axis=1)
                             for w in tape.T])
    v = 800/(400*np.sqrt(2/3))*(exact[:,3]-exact[:,3:].mean(axis=1))
    va = np.column_stack((exact[:,3],v))
    # Midpoint FFT of a piecewise constant signal times sinc equals the
    # continuous-time integral if every physical edge is on the sample grid.
    errors = []
    for a,n in ((native,20000000),(common,2000000)):
        err = np.abs(a[bins,:2]*np.sinc(bins[:,None]/n)-va)
        errors.append(dict(dt_ns=20000000//n,gate_max=err[:,0].max(),bridge_max=err[:,1].max()))
        if err.max()>1e-11:
            raise ValueError("rectangular pulse integral vs FFT mismatch")
    write(root/"integral_check.csv",errors)
    write(root/"six_gates.csv",[dict(Hz=k*50, **dict(zip(["ESS_A","ESS_B","ESS_C","PV_A","PV_B","PV_C"],
                                                           np.abs(g))), bridge_A=abs(u))
                                for k,g,u in zip(bins,exact,v)])
    if not edges:
        return
    # Integer ns from the start of the analysis window. These tapes contain
    # no fully clamped leg, so each pulse has two internal edges.
    expected = {}
    for k, widths in enumerate(tape):
        for j,w in enumerate(widths):
            rise = 10*(2500-round(w*2500))
            if not 0 < rise < 25000:
                raise ValueError("this edge audit requires unsaturated PWM")
            for t in (k*50000+rise,k*50000+50000-rise):
                expected[t] = expected.get(t,0) | (1<<j)
    times = sorted(expected)
    mesh = sorted(set(times).union(range(0,20000001,1000)))
    adj = {t:(t-a,b-t) for a,t,b in zip(mesh,mesh[1:],mesh[2:])}
    log = np.loadtxt(edges,delimiter=",",skiprows=1)
    log = log[(log[:,0]>=.44)&(log[:,0]<.46)]
    if len(log)!=len(times):
        raise ValueError("edge count mismatch")
    records, state = [], 0
    for (te,pre,post,old,new,mask),t in zip(log,times):
        before,after = adj[t]
        if (abs(te*1e9-440000000-t)>1e-4 or abs(pre*1e9-before)>1e-4 or abs(post*1e9-after)>1e-4
                or mask!=expected[t] or old!=state or new!=state^expected[t]):
            raise ValueError(f"edge mismatch at {t} ns")
        state = int(new)
        records.append(dict(offset_ns=t,before_ns=before,after_ns=after,old=int(old),new=state,mask=int(mask)))
    write(root/"edge_audit.csv",records)
    print("audited events, multi-leg events, minimum separation (ns)",
          len(times), sum(x.bit_count()>1 for x in expected.values()), min(np.diff(times)))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--root", type=Path, required=True)
    p.add_argument("--exe", type=Path)
    p.add_argument("--io", type=Path)
    p.add_argument("--scenario", choices=["main","fault"], default="main",
                   help="Use fault only for g4_05p15_coop, default is g1_main_xd")
    p.add_argument("--trace", type=Path, help="Optional matching standard board waveform for boundary current verification")
    p.add_argument("--edges", type=Path, help="Check all 6 legs against the actual steps=50, edge_steps=1 event log")
    args = p.parse_args()
    root = args.root.resolve()
    root.mkdir(parents=True, exist_ok=True)
    if args.exe:
        if not args.io:
            p.error("--exe requires --io capture for the given scenario")
        x = np.loadtxt(args.io, delimiter=",", skiprows=1, max_rows=9200)
        if x.shape != (9200,37) or not np.array_equal(x[:,0], np.arange(9200)) or not np.array_equal(x[1:,24:30], x[:-1,30:36]):
            raise ValueError("PWM latch mismatch")
        x[:,24:30].astype("<f8").tofile(root/"active.bin")
        with (root/"runtime.csv").open("w") as f:
            subprocess.run([str(args.exe.resolve()),"active.bin",args.scenario], cwd=root, check=True, stdout=f)

    with (root/"runtime.csv").open() as f:
        runs = list(csv.DictReader(f))
    f = np.arange(10001)*50.
    native = np.memmap(root/"ref1ns.f64", mode="r", dtype="<f8", shape=(20000000,3))
    spec_native = spectra(native)
    # 10 ns is the physical resolution of this 2500-count center-aligned tape.
    # Compare identical sample instants. Reference i(t) at the 10 ns bin centre
    # is the interpolation of two neighbouring 1 ns samples.
    ref = (native[4::10]+native[5::10])*.5
    sref = spectra(ref)
    names = ("gate","bridge","current")
    np.savez_compressed(root/"reference.npz", hz=f, native=spec_native, common=sref)
    stats, details, harmonics = [], {}, []
    # Independent continuous-time rectangular-pulse integrals, one per leg.
    tape = np.fromfile(root/"active.bin", dtype="<f8").reshape(9200,6)[8800:]
    check_pwm(root, tape, spec_native, sref, args.edges)
    full = np.fromfile(root/"full1ns.f64", dtype="<f8").reshape(ref.shape)
    sfull = spectra(full)
    if not np.array_equal(full[:,:2],ref[:,:2]):
        raise ValueError("1 ns reference gate or bridge mismatch")
    carrier = (f>=15000)&(f<=25000)
    def rms(y):
        return np.sqrt(np.mean(np.square(y)))
    for row in runs:
        key = row["mode"]
        if key == "ref1ns":
            a = ref
        else:
            a = np.fromfile(root/(key+".f64"), dtype="<f8").reshape(-1,3)
        if a.shape != ref.shape or not np.isfinite(a).all():
            raise ValueError(key)
        spec = spectra(a)
        details[key] = spec
        r = dict(mode=key, intervals=int(row["intervals"]), pulse_mismatch_pct=100*np.mean(a[:,0]!=ref[:,0]))
        for j,name in enumerate(names):
            diff = a[:,j]-ref[:,j]
            r[name+"_rms"] = rms(diff)
            r[name+"_peak"] = np.max(abs(diff))
            # Norm of complex spectral residual, including phase error.
            for label,l,h in (("base",50,5000),("carrier",15000,25000),("carrier2",35000,45000),("wide",50,500000)):
                band = (f>=l)&(f<=h)
                r[name+"_"+label+"_pct"] = 100*np.linalg.norm(spec[band,j]-sref[band,j])/np.linalg.norm(sref[band,j])
        r["current_rms_vs_full"] = rms(a[:,2]-full[:,2])
        r["current_carrier_pct_vs_full"] = 100*np.linalg.norm(spec[carrier,2]-sfull[carrier,2])/np.linalg.norm(sfull[carrier,2])
        stats.append(r)
        for hz in (50,19900,19950,20000,20050,20100,39950,40000,40050,60000,80000,100000):
            harmonics.append(dict(mode=key,Hz=hz,**dict(zip(names,np.abs(spec[hz//50])))))
        print(key,r["pulse_mismatch_pct"],r["current_rms"],r["current_carrier_pct"],flush=True)
    if args.trace:
        with args.trace.open() as src:
            h=next(src).strip().split(",")
            t,d,q=np.loadtxt(src, delimiter=",", skiprows=8800, max_rows=400,
                             usecols=[h.index(k) for k in ("t","pd","pq")]).T
        expected=d*np.cos(2*np.pi*50*t)-q*np.sin(2*np.pi*50*t)
        # First two midpoints (5 ns,15 ns) are in the same linear segment.
        if np.max(tape)>=1-15e-9/25e-6 or not np.allclose(t,np.arange(8800,9200)/20000,rtol=0,atol=1e-12):
            raise ValueError("unsupported pulse width or wrong waveform window")
        ia=np.fromfile(root/"edge50x1.f64",dtype="<f8").reshape(-1,3)[:,2]
        residual=1.5*ia[::5000]-.5*ia[1::5000]-expected
        if not np.isfinite(residual).all() or abs(residual).max()>1e-9:
            raise ValueError("replayed current disagrees with the board trace. Check --scenario and --io.")
        write(root/"boundary_check.csv",[dict(t=ti,expected=y,delta=e) for ti,y,e in zip(t,expected,residual)])
    np.savez_compressed(root/"spectra.npz",hz=f,**details)
    write(root/"errors.csv",stats)
    write(root/"harmonics.csv",harmonics)
    print("native versus common grid relative FFT residual, up to 500 kHz",
          np.linalg.norm(sref[1:]-spec_native[1:],axis=0)/np.linalg.norm(spec_native[1:],axis=0))


if __name__ == "__main__":
    main()

