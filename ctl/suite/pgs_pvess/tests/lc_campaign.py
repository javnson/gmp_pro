"""Reproduce the LC + transition damping comparisons. Python 3.10+, Windows IPC."""
import argparse
import hashlib
from pathlib import Path
import subprocess

GRID = [1.1, 1.25, 1.4, 1.5, 1.55, 1.6, 1.65, 1.7, 1.75, 1.8, 1.85,
        1.9, 1.95, 2, 2.1, 2.2, 2.3, 2.4, 2.5, 2.6, 2.8, 3, 3.5, 4, 4.5, 5]
MODES = {'gfl':'mode=fixed a=0', 'gfm':'mode=fixed a=1',
         'f':'mode=timed trigger=.4034', 'r':'mode=timed trigger=.4034 reverse=1',
         'fd':'mode=timed trigger=.4034 damp=3', 'rd':'mode=timed trigger=.4034 reverse=1 damp=3'}
MAIN = 'pre=2.5 post=1.85 threshold=2.15'
SMALL = 'pre=2 post=1.85 threshold=1.925 hyst=.025'
BACK = 'pre=1.85 post=2.5 reverse=1 threshold=2.15'
ARMS = {'0':'', '3':'damp=3', 'sym':'damp=2', 'always':'damp=1',
        'nogate':'damp=4', 'linear':'linear=1', 'gfl':'mode=fixed a=0', 'gfm':'mode=fixed a=1',
        'slow':'duration=.6 t=1.4', 'diag':'damp=3 kqj=0', 'quad':'damp=3 kd=0'}
def cases():
    for study, params in [('main', MAIN), ('small', SMALL), ('back', BACK)]:
        for key, option in ARMS.items():
            duration = 'duration=.1' if study == 'small' and key != 'slow' else ''
            yield 'waves/'+study+key, f'{params} {duration} {option}'
    for i, scr in enumerate(GRID):
        # Same grid impedance increment for paired runs with a stable GFL endpoint.
        pre = 1/(1/scr - .08) if scr >= 1.55 else 2.5
        for key, option in MODES.items():
            yield f'scan/s{i}_{key}', f'pre={pre:.12g} post={scr} {option} logstart=.28 stride=2'
    for damp in (0,3):
        for n in (16,32):
            yield f'waves/ref{n}_{damp}', f'{MAIN} damp={damp} steps={n}'
        for val in (0,.05,.20):
            yield f'scan/rc{val}_{damp}', f'{MAIN} damp={damp} rc={val} stride=2'
        for val in (.02,.04,.08,.1):
            yield f'scan/b{val}_{damp}', f'{MAIN} damp={damp} bc={val} stride=2'
        for t in (.06,.10,.15,.3,.4,.6):
            yield f'scan/t{t}_{damp}', f'{MAIN} damp={damp} duration={t} stride=2 t=1.4'
        for scr in [1.6,1.85,2.,2.5,3.,5.]:
            for ib in (-.6,0,.6):
                for fp in (235,375,575):
                    yield f'scan/m{scr}_{ib}_{fp}_{damp}', (
                        f'pre=3.5 post={scr} ib={ib} fp={fp} damp={damp} mode=timed trigger=.4034 stride=2')
    for arm in (0,1,2,3,4):
        for event, jump in ((.3,30),(.5,15),(.7,15),(.5,-15)):
            yield f'waves/sag{event}_{jump}_{arm}', (
                f'{MAIN} damp={arm} sag={event} jump={jump} fault=.45 clear=.49 t=1.2')
        for a in (0,1):
            yield f'scan/noise{a}_{arm}', f'pre=4 post=4 mode=fixed a={a} damp={arm} noise=.001 seed=581'
    for key, option in [('rl','lc=0'),('rld','lc=0 damp=3')]:
        yield 'waves/'+key, MAIN+' '+option

def run(exe, folder, jobs, ipc=True):
    for sub in ('waves','scan'):
        (folder/sub).mkdir(parents=True,exist_ok=True)
    args={}
    for name, opt in cases():
        assert name not in args
        args[name] = 'pwm=1 '+('' if 'lc=0' in opt else 'lc=1 ')+opt
    (folder/'lc_cases.txt').write_text(''.join(f'out={k}.csv {v}\n' for k,v in args.items()),encoding='ascii')
    subprocess.run([exe,'batch=lc_cases.txt',f'jobs={jobs}'],cwd=folder,check=True)
    if ipc:
        for name in ['main0','main3','small0','small3','back0','back3']:
            key='waves/'+name
            subprocess.run([exe,f'out={key}_ipc.csv','ipc=1',*args[key].split()],cwd=folder,check=True)
            def sha(tail):
                return hashlib.sha256((folder/(key+tail+'.csv')).read_bytes()).hexdigest()
            if sha('') != sha('_ipc'):
                raise RuntimeError('IPC discrepancy: '+key)
            print(key,sha(''))

if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('exe',type=Path)
    p.add_argument('folder',type=Path)
    p.add_argument('--jobs',type=int,default=8)
    p.add_argument('--skip-ipc',action='store_true')
    a=p.parse_args()
    run(a.exe.resolve(),a.folder.resolve(),a.jobs,not a.skip_ipc)

