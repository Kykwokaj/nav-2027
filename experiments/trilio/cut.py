import sys,numpy as np
from pathlib import Path
src,out,a,b=Path(sys.argv[1]),Path(sys.argv[2]),float(sys.argv[3]),float(sys.argv[4])
gaps=[float(x) for x in sys.argv[5:]]  # optional: gap start, gap length, LiDAR only
PT=np.dtype([("t","<i8"),("p","<f8",3)]);IMU=np.dtype([("t","<i8"),("g","<f8",3),("a","<f8",3)])
f=src/"sensors.bin";n=np.fromfile(f,"<u8",2,offset=8)
imu=np.memmap(f,IMU,"r",24,int(n[0]));pt=np.memmap(f,PT,"r",24+imu.nbytes,int(n[1]))
t0=int(imu["t"][0]);lo,hi=t0+int(a*1e9),t0+int(b*1e9)
i=imu[(imu["t"]>=lo)&(imu["t"]<hi)];j=np.searchsorted(pt["t"],[lo,hi]);p=pt[j[0]:j[1]]
if gaps:
    both=len(gaps)>2 and gaps[-1]==-1; g=gaps[:-1] if both else gaps
    for a0,d in zip(g[::2],g[1::2]):
        keep=lambda t:(t<lo+int(a0*1e9))|(t>=lo+int((a0+d)*1e9))
        p=p[keep(p["t"])]
        if both: i=i[keep(i["t"])]
out.mkdir(parents=True)
with open(out/"sensors.bin","wb") as g:
    g.write(b"TLIOIN01"+np.array([len(i),len(p)],"<u8").tobytes());i.tofile(g);p.tofile(g)
(out/"report.json").write_text((src/"report.json").read_text())
print(out.name,len(i),len(p))
