"""Localize in a map made from the first 100 s, starting at 15 later moments of the same drive."""
import json,subprocess,sys,itertools,math
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import numpy as np
S=Path(sys.argv[1]);out=S/'loc'
ref={v:np.loadtxt(S/f'tlruns/full-{v}/full/corrected.tum') for v in('old','new')}   # first100 has the same start, so this is the map frame
def pose(R,t):
    i=min(np.searchsorted(R[:,0],t),len(R)-1); x,y,z,qx,qy,qz,qw=R[i,1:]
    return x,y,z,math.atan2(2*(qw*qz+qx*qy),1-2*(qy*qy+qz*qz))
t0=json.load(open(S/'inputs/full/report.json'))['first_imu_ns']
starts=[100+9*i for i in range(15)]
zones={'1.5x1.5':0.75,'3x3':1.5,'10x10':5.0,'none':None}
def run(a):
    v,m,s,(z,h)=a; d=out/f'{v}-{m}-{s}-{z}'
    x,y,zz,yaw=pose(ref[m],t0+int((s+1)*1e9))
    c=[str(S/f'tl-{v}/target/release/trilio-replay'),'--config',str(S/'common.toml'),'--skip-s',str(s),'--prior-map',str(S/f'first100-{m}.tlmap'),'--relocalize','--reloc-height','0','--output',str(d)]
    if h: c+=['--reloc-region',f'{x-h},{y-h},{-math.pi},{x+h},{y+h},{math.pi}']
    c.append(str(S/'inputs/full')); r=subprocess.run(c,capture_output=True,text=True)
    f=d/'full'
    if r.returncode: return (*a[:3],z,None,None,None,r.stderr[-200:])
    m_=np.loadtxt(f/'map.tum',ndmin=2)
    if m_.size==0: return (*a[:3],z,None,None,None,'')
    first=(m_[0,0]-t0)/1e9-s; e=[math.dist(p[1:3],pose(ref[m],p[0])[:2]) for p in m_[::40]]
    return (*a[:3],z,first,float(np.median(e)),float(max(e)),'')
if __name__=='__main__':
    J=[(v,m,s,z) for v,m in (('old','old'),('new','old'),('new','new')) for z in zones.items() for s in starts]
    with ThreadPoolExecutor(5) as ex: R=list(ex.map(run,J))
    json.dump(R,open(out/'result.json','w'))
    for k,g in itertools.groupby(R,key=lambda r:(r[0],r[1],r[3])):
        g=list(g); T=[r[4] for r in g if r[4] is not None]; E=[r[5] for r in g if r[5] is not None]
        print(k,f'found {len(T)}/{len(g)}  time to first median {np.median(T) if T else -1:.1f} s worst {max(T) if T else -1:.1f}  error median {np.median(E)*100 if E else -1:.1f} cm worst {max(E)*100 if E else -1:.1f} cm', next((r[7] for r in g if r[7]),''))
