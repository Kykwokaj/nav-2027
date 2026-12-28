"""The driver's start-up interruption (1.4 s, then 4.4 s, 3.5 s later) at 6 places of the drive, with and without the IMU, mapping and localizing."""
import json,subprocess,sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import numpy as np
S=Path(sys.argv[1]);out=S/'gapruns';out.mkdir(exist_ok=True);P=sys.executable
starts=[0,24,95,120,150,40]     # the last one is while driving
def cut(a):
    s,b=a;d=out/f'in-{s}-{b}'
    if not d.exists(): subprocess.run([P,S/'cut.py',S/'inputs/full',d,str(s),str(s+45),'2','1.4','6.9','4.4']+(['-1'] if b else []),check=True,capture_output=True)
def run(a):
    v,s,b,loc=a;d=out/f'{v}-{s}-{b}-{loc}'
    c=[S/f'tl-{v}/target/release/trilio-replay','--config',S/'common.toml','--output',d]
    if loc: c+=['--prior-map',S/'first100-old.tlmap','--relocalize','--reloc-height','0']
    r=subprocess.run([str(x) for x in c+[out/f'in-{s}-{b}']],capture_output=True,text=True)
    if r.returncode: return (*a,'error '+r.stderr[-150:],None,None,None)
    f=d/f'in-{s}-{b}'; H=[json.loads(l) for l in open(f/'health.jsonl')]
    if not H: return (*a,'no output',None,None,None)
    t0=json.load(open(S/'inputs/full/report.json'))['first_imu_ns']+int(s*1e9)
    st=[((h['t_ns']-t0)/1e9,h['health']['state']) for h in H]
    after=[t for t,x in st if t>11.3 and x!='Ok']; ok=[t for t,x in st if t>11.3 and x=='Ok']
    m=np.loadtxt(f/'map.tum',ndmin=2) if loc else np.empty((0,8))
    return (*a,st[-1][1],round(ok[0]-11.3,2) if ok else None,round(sum(1 for t,x in st if t>11.3 and x=='Lost')*.025,1),round((m[0,0]-t0)/1e9,1) if m.size else None)
if __name__=='__main__':
    with ThreadPoolExecutor(5) as ex:
        list(ex.map(cut,[(s,b) for s in starts for b in(0,1)]))
        R=list(ex.map(run,[(v,s,b,l) for b in(0,1) for l in(0,1) for v in('old','mid','new') for s in starts]))
    print('version start IMU-cut localizing | state at end, s until Ok after the last gap, s Lost after it, first map fix at')
    for r in R: print(*r)
