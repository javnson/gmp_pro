"""Windows: python -B compare_campaign.py <pvess_sil.exe> <outside-output-dir> [--jobs 12]"""
from pathlib import Path
import subprocess,sys,argparse,csv,itertools
METHODS=['x','y','gao','latch','track']
def grid():
 for rev,s in itertools.product([0,1],[1.55,1.6,1.7,1.85,2,2.2,2.5,3,4,5]):
  yield 'paired',rev,1/(1/s-.08),s,.2,.4034,''
 for rev,pre,ends in [(0,2.5,[1.55,1.6,1.7,1.8,1.85,1.9,2,2.04]),(1,1.85,[2.26,2.3,2.4,2.5,2.6,2.8,3,3.5])]:
  for s in ends:yield 'auto',rev,pre,s,.2,0,''
 for rev,pre,s in [(0,2.5,1.85),(1,1.85,2.5)]:
  for t in [.04,.1,.2,.4]:yield 'duration',rev,pre,s,t,.4034,''
  for t in [.401,.4034,.405,.41,.42,.44,.5,.6]:yield 'timing',rev,pre,s,.2,t,''
  for sag,jump in itertools.product([.3,.5,.7],[-15,15]):
   yield 'fault',rev,pre,s,.2,0,f'sag={sag} jump={jump} fault=.45 clear=.49'
  for amp in [.0005,.002]:
   yield 'noise',rev,pre,s,.2,0,f'noise={amp} seed=581'
  for ib,fp in itertools.product([-.6,0,.6],[235,375,575]):
   yield 'drift',rev,pre,s,.2,.4034,f'ib={ib} fp={fp}'
  for b in [.02,.10]:yield 'cap',rev,pre,s,.2,.4034,f'bc={b}'
def cases():
 for i,(test,rev,pre,post,duration,trigger,extra) in enumerate(grid()):
  opt='threshold=2.15' if not trigger else f'mode=timed trigger={trigger}'
  for m in METHODS:
   tag=f'c{i:03d}_{m}'
   options=(f'pwm=1 lc=1 method={m} pre={pre:.13g} post={post} reverse={rev} duration={duration} '
            f'logstart=.325 t=1.05 {opt} {extra}').strip()
   yield [tag,test,i,m,rev,pre,post,duration,trigger,extra,options]
def run(exe,folder,jobs):
 (folder/'scan').mkdir(parents=True,exist_ok=True)
 rows=list(cases())
 with (folder/'campaign.csv').open('w',newline='') as f:
  w=csv.writer(f);w.writerow('tag test id method reverse pre post duration trigger extra options'.split());w.writerows(rows)
 (folder/'campaign.txt').write_text(''.join(f'out=scan/{row[0]}.csv {row[-1]}\n' for row in rows),encoding='ascii')
 subprocess.run([exe,'batch=campaign.txt',f'jobs={jobs}'],cwd=folder,check=True)
if __name__=='__main__':
 p=argparse.ArgumentParser()
 p.add_argument('exe',type=Path);p.add_argument('folder',type=Path);p.add_argument('--jobs',type=int,default=12)
 a=p.parse_args()
 run(a.exe.resolve(),a.folder.resolve(),a.jobs)

