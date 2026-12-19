"""Reproducible SIL event, ablation, sweep and concurrency runs. Python 3.10+."""
import argparse,hashlib,subprocess,itertools,time
from pathlib import Path
B='xb=.15 xp=.08 fb=400 fp=400 zb=40 zp=40 tb=.002 tp=.0005 rv=.05 xv=.05 post=1.5'
C='xb=.11 zb=60 zp=60 tb=.0025'
ARMS={'gfl':'mode=fixed a=0','gfm':'mode=fixed a=1','auto':'','detune':'zp=10','linear':'linear=1'}
AUX={'Aquiet':'low=1','Aauto':'low=1 pre=3','Alock':'low=1 pre=3 mode=fixed a=0','small':'duration=.1 pre=1.75 threshold=1.675 hyst=.025','reverse':'pre=1.6 post=2.5 reverse=1',
     'Bauto':B,'Bfixed':B+' mode=fixed','Cauto':C,'nofault':'pre=1.6',
     's16':'steps=16','s32':'steps=32','charge':'ib=-.6','early':'duration=.12',
     'no_delay_trigger':'mode=timed trigger=.400','long':'duration=.32'}
FREQ=[10,20,30,40,50,60,70,75,80,85,90,95,100,105,110,115,120,125,130,135,140,145,150,155,160,165,170,175,180,190,200,210,220,230,240,250,270,290,310,350,400,450,500,600,750,900,1100,1400,1800,2200]
AV=[0,.1,.218,.35,.545,1.,.2,.7]
def wave(name,opt):
    raw=' raw=edges.csv rawstart=.475 rawend=.477' if name=='auto' else ''
    return f'out={name}.csv pwm=1 {opt}{raw}'
def matrix():
    for name,opt in {**ARMS,**AUX}.items():yield wave(name,opt)
    for name,opt in {**ARMS,'small':AUX['small']}.items():yield f'out={name}_avg.csv {opt}'
    for n,(s,t,z) in enumerate(itertools.product([1.52,1.56,1.6,1.64,1.68],[.08,.12,.16,.2,.24,.28,.32],[54,58,62,66])):
        yield f'out=scan{n}.csv post={s} duration={t} zp={z} pwm=1 stride=5 t=.92 logstart=.34'
def freqruns():
    # Stiff PCC avoids exciting an unstable closed-loop equilibrium during identification.
    for n,a in enumerate(AV):
        for pwm,axis in itertools.product([0,1],[0,1]):
            for sig in ([1,-1] if pwm else [1]):
                yield (f'out=y_{n}_{pwm}_{axis}_{sig}.csv mode=fixed a={a} clamp=1 axis={axis} '
                       f'amp={sig*.00002} pwm={pwm} t=1 logstart=.6 compact=1 tones='+','.join(map(str,FREQ)))
def launch(exe,folder,group,jobs):
    folder.mkdir(exist_ok=True,parents=True)
    def execute(*args):
        print('>',*args,flush=True)
        subprocess.run([exe,*args],check=True,cwd=folder)
    if group in ['all','ipc']:
        for name,opt in ARMS.items():
            args=wave(name,opt).split()[1:]
            args=[s for s in args if not s.startswith('raw')]
            execute(f'out={name}_ipc.csv','ipc=1',*args)
    if group in ['event','all','freq']:
        files=list(matrix()) if group!='freq' else []
        if group!='event':files.extend(freqruns())
        (folder/'cases.txt').write_text('\n'.join(files)+'\n',encoding='ascii')
        execute('batch=cases.txt',f'jobs={jobs}')
    if group in ['all','ipc']:
        for name in ARMS:
            digest=lambda ext:hashlib.sha256((folder/(name+ext+'.csv')).read_bytes()).hexdigest()
            if digest('_ipc')!=digest(''):raise AssertionError('different worker result for '+name)
            print(name,digest(''))
if __name__=='__main__':
    ap=argparse.ArgumentParser()
    ap.add_argument('exe',type=Path)
    ap.add_argument('folder',type=Path)
    ap.add_argument('--jobs',type=int,default=8)
    ap.add_argument('--group',choices=['all','event','freq','ipc'],default='all')
    args=ap.parse_args()
    begin=time.monotonic()
    launch(args.exe.resolve(),args.folder.resolve(),args.group,args.jobs)
    print('seconds',time.monotonic()-begin)

