"""Stationary starts with a start zone that does not contain the robot: does it localize wrongly?"""
import sys,json,math,numpy as np
import loc
from concurrent.futures import ThreadPoolExecutor
import subprocess
S=loc.S; out=S/'zone'; out.mkdir(exist_ok=True)
def run(a):
    v,s,k,off=a; ang=k*math.pi/3; x,y,_,_=loc.pose(loc.ref['old'],loc.t0+int((s+1)*1e9)); cx,cy=x+off*math.cos(ang),y+off*math.sin(ang)
    d=out/f'{v}-{s}-{k}-{off}'
    subprocess.run([str(S/f'tl-{v}/target/release/trilio-replay'),'--config',str(S/'common.toml'),'--prior-map',str(S/'first100-old.tlmap'),'--relocalize','--reloc-height','0','--output',str(d),'--reloc-region',f'{cx-1.5},{cy-1.5},{-math.pi},{cx+1.5},{cy+1.5},{math.pi}',str(S/f'gapruns/quiet-{s}')],capture_output=True)
    f=list(d.glob('*/map.tum'))
    m=np.loadtxt(f[0],ndmin=2) if f and f[0].stat().st_size else np.empty((0,8))
    return v,off,(None if not m.size else math.dist(m[0,1:3],(x,y)))
if __name__=='__main__':
    P=sys.executable
    for s in (100,125,150): subprocess.run([P,str(S/'cut.py'),str(S/'inputs/full'),str(S/f'gapruns/quiet-{s}'),str(s),str(s+22)],capture_output=True)
    with ThreadPoolExecutor(5) as ex: R=list(ex.map(run,[(v,s,k,o) for v in('old','new') for o in(2.5,4.0) for s in(100,125,150) for k in range(6)]))
    for v in('old','new'):
        for o in(2.5,4.0):
            g=[r[2] for r in R if r[0]==v and r[1]==o]; w=[e for e in g if e is not None]
            print(v,'zone 3x3 m, centre',o,'m off:',len(w),'of',len(g),'gave a position, errors m',np.round(sorted(w),2))
