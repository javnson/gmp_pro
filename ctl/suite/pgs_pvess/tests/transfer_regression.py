"""Cross-check both synchronizers, reference capture, IPC and the legacy paths."""
import csv, math, subprocess, sys, tempfile
from pathlib import Path

def check(exe, folder):
    common = 'pwm=1 lc=1 mode=timed trigger=.4034 duration=.04 t=.46 logstart=.39'
    for rev in [0, 1]:
        options = common + (' reverse=1 pre=1.85 post=2.5' if rev else ' pre=2.5 post=1.85')
        for name in ['x', 'y', 'gao', 'latch', 'track', 'original', 'linear']:
            method = ('linear=1' if name == 'linear' else '' if name == 'original' else 'method='+name)
            args = [*options.split(), *method.split()]
            subprocess.run([exe, *args, 'out='+name+'.csv'], cwd=folder, check=True)
            if sys.platform == 'win32' and name in ['y','gao','latch','track']:
                subprocess.run([exe, *args, 'out=ipc.csv', 'ipc=1'], cwd=folder, check=True)
                assert (folder/'ipc.csv').read_bytes() == (folder/(name+'.csv')).read_bytes()
        def data(n):
            with (folder/(n+'.csv')).open() as f:
                return [{k:float(v) for k,v in r.items()} for r in csv.DictReader(f)]
        start = data('original')
        idx = next(j for j,r in enumerate(start) if r['fire'])
        assert start[idx]['t'] == .4034
        for name in ['x','y','gao','latch','track']:
            d = data(name)
            assert len(d)==len(start)
            legacy = start if name=='x' else data('linear') if name=='y' else None
            for i,r in enumerate(d):
                if i<idx or legacy:
                    ref = (legacy or start)[i]
                    for k,v in ref.items():
                        assert abs(v-r[k])<1e-7, (k,v,r[k])
                assert r['a_sync']==(r['a'] if legacy else float((i>=idx)!=bool(rev)))
                if i<idx or i>=idx+800 or legacy:
                    assert r['corr_d']==r['corr_q']==0
            if name=='latch':
                for k in ['b_rd','b_rq']:
                    assert d[idx][k]==d[idx-1][k]
            if name=='gao':
                u=d[idx]
                c,s=math.cos(u['b_angle']),math.sin(u['b_angle'])
                if rev:
                    assert abs(u['b_rd']-u['bd']*c-u['bq']*s)<1e-8
                    assert abs(u['b_rq']+u['bd']*s-u['bq']*c)<1e-8
                else:
                    q=u['b_hq']*c-u['b_hd']*s
                    assert abs(u['b_rd']-(.6-.09*q/.0181))<1e-7
                    assert abs(u['b_rq']+.10*q/.0181)<1e-7
            if name=='track':
                assert math.hypot(d[idx]['corr_d'],d[idx]['corr_q'])>1e-4
    for opt in ['method=bad','method=y linear=1','method=latch damp=1','method=track track_hz=0',
                'method=gao mode=fixed','method=gao low=1','method=x track_hz=10']:
        assert subprocess.run([exe,*opt.split()],cwd=folder,capture_output=True).returncode!=0

if __name__=='__main__':
    with tempfile.TemporaryDirectory() as temp:
        check(Path(sys.argv[1]).resolve(),Path(temp))

