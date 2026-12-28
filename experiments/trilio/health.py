import json,sys,numpy as np
from collections import Counter
for r in sys.argv[1:]:
    k=r.split('/')[-1]
    H=[json.loads(l) for l in open(f'{r}/health.jsonl')]; t=np.loadtxt(f'{r}/corrected.tum'); t0=H[0]['t_ns']-10**9
    s=[(h['t_ns']-t0,h['health']['state'],h['health']['reasons']) for h in H]
    print(r,dict(Counter(x[1] for x in s)),'path %.2f m end %s'%(np.hypot(*np.diff(t[::20,1:3],axis=0).T).sum(),t[-1,1:4].round(3)))
    p=None;n=0
    for a,b,c in s:
        if b!=p and n<12: print('   %.2f s %s reasons %s'%(a/1e9,b,c)); n+=1
        p=b
