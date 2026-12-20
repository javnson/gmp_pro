"""Regression of the LC circuit, online scheduling and damping in one fixture."""
from pathlib import Path
import csv
import math
import subprocess
import sys
from tempfile import TemporaryDirectory

MAIN = "pre=2.5 post=1.85 threshold=2.15"
BACK = "pre=1.85 post=2.5 reverse=1 threshold=2.15"

def check(exe, path):
    cases = {}
    for case, parameters in [('forward', MAIN), ('reverse', BACK),
                             ('locked0', MAIN+' mode=fixed a=0'), ('locked1', MAIN+' mode=fixed a=1')]:
        for mode in (0, 3):
            cases[case+str(mode)] = f'lc=1 pwm=1 {parameters} damp={mode} t=.85'
    cases['ideal'] = 'lc=1 rc=0 pwm=1 '+MAIN+' damp=3 steps=16 t=.85'
    cases['guard'] = 'lc=1 pwm=1 '+MAIN+' damp=3 sag=.5 jump=15 fault=.45 clear=.49 t=.85'
    (path/'cases.txt').write_text(''.join(f'out={n}.csv {p}\n' for n,p in cases.items()), encoding='ascii')
    subprocess.run([exe, 'batch=cases.txt', 'jobs=4'], cwd=path, check=True)
    signals={}
    pp={}
    for name in cases:
        with (path/(name+'.csv')).open() as f:
            rows=list(csv.DictReader(f))
        assert len(rows)==17000
        assert all(math.isfinite(float(row['p_P'])) for row in rows)
        assert abs(float(rows[0]['gq'])) > .05  # reactive shunt current
        if name.startswith('locked'):
            # The recorded gate may differ. Physical signals are identical.
            signals[name]=[(x['bd'],x['pq'],x['vd'],x['b_ud'],x['p_P']) for x in rows]
            assert not any(int(x['fire']) for x in rows)
        else:
            reverse=name.startswith('reverse')
            assert .4 < next(float(x['t']) for x in rows if int(x['fire'])) < .41
            assert abs(float(rows[8300]['estimate'])-(2.5 if reverse else 1.85)) < .001
            assert float(rows[-1]['a'])==(0 if reverse else 1)
        added=[math.hypot(float(x['add_d']),float(x['add_q'])) for x in rows]
        assert max(added[12500:])==0 and max(added[:8000])==0
        if name=='forward3':
            assert .01 < max(added) < .05
            assert not any(int(x['b_limit'])+int(x['p_limit']) for x in rows)
        if name=='guard':
            assert min(float(x['gate']) for x in rows)==0.
            assert all(y==0. for x,y in zip(rows,added) if float(x['gate'])==0.)
        samples=[float(x['p_P']) for x in rows[8600:12001]]
        pp[name]=max(samples)-min(samples)
    for a in ('0','1'):
        assert signals['locked'+a+'0']==signals['locked'+a+'3']
    assert .9 < pp['forward0'] < .95
    assert pp['forward3'] < .03 and pp['ideal'] < .03
    if sys.platform=='win32':
        subprocess.run([exe,'out=ipc.csv','ipc=1',*cases['forward3'].split()],cwd=path,check=True)
        assert (path/'ipc.csv').read_bytes()==(path/'forward3.csv').read_bytes()
    print('PV power peak-to-peak', pp)

if __name__=='__main__':
    with TemporaryDirectory() as folder:
        check(Path(sys.argv[1]).resolve(),Path(folder))
