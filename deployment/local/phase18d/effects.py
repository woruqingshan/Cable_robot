"""Seed-matched endpoint separation in the uncalibrated source frame."""
import json,sys,gzip,itertools
from pathlib import Path
import numpy as np
from deployment.local.phase18d.stats import stats

d=Path(sys.argv[1])
rows=list(map(json.loads,gzip.open(d/'rows.jsonl.gz','rt')))
keys=sorted({r['key'] for r in rows})
seeds=sorted({r['seed'] for r in rows})
index={(x['i'],x['seed'],x['key']):x for x in rows}
def array(k,field):
    return np.array([[index[i,s,k][field] for i in range(3)] for s in seeds])
res={}
for left,right in itertools.combinations(['A1','A2','A3','A7','A8','B1','B2','B3','A5','E1','E2','E3','E4','L'],2):
    delta=array(left,'path')[:,:,:,:3]-array(right,'path')[:,:,:,:3]
    data={}
    for h in [1,3,5,6,10]:
        z=delta[:,:,h-1,:].mean(1)
        unit=z/np.maximum(1e-12,np.linalg.norm(z,axis=1,keepdims=True))
        data[h]=dict(seed_mean_vector=z.mean(0).tolist(),seed_sd=z.std(0).tolist(),
                     lengths=stats(np.linalg.norm(z,axis=1)),concentration=np.linalg.norm(unit.mean(0)))
    res[left+'-'+right]=data
for suffix in ['','.crop0','.crop1']:
    out={}
    for a,b in [('A1','A2'),('A1','A3')]:
        x,y=[array(k+suffix,'a')[:,:,:,:3] for k in [a,b]]
        dist=lambda a,b:np.linalg.norm(a-b,axis=(-2,-1))
        across=np.array([dist(m,n) for z in [x,y] for m,n in itertools.combinations(z,2)])
        out[a+'-'+b]=dict(signal=stats(dist(x,y)),seed=stats(across),ratio=dist(x,y).mean()/across.mean())
    res['ratio'+suffix]=out
res['timing_s_excluding_first']=stats([x['elapsed_s'] for x in rows[1:]])
(d/'effects.json').write_text(json.dumps(res,indent=1))
