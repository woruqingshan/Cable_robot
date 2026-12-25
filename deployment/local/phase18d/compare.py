"""Strict prefix counts with paired frozen D1 predictions."""
import json, gzip, sys
import numpy as np
from pathlib import Path
from collections import Counter
from deployment.local.phase1_trajectory import strict

def summary(rows, key, mode):
    lengths=[]
    reasons=Counter()
    for row in rows:
        n=0
        for z in row[key]:
            if not z['ik']:why=z['reason']
            elif mode=='ik':why=None
            elif mode=='encode':why=z.get('reject')
            elif mode=='round':why=z.get('reject') or (None if strict(z['round_err']) else 'rounded FK')
            else:why=None if 'candidate' in z else 'no strict neighbor'
            if why:
                reasons[why]+=1
                break
            n+=1
        lengths.append(n)
    def counts(v):return [sum(n>=k for n in v) for k in (1,3,5,6,10)]
    allsteps=[s for r in rows for s in r[key]]
    return dict(prefix=counts(lengths),failure=reasons,by_seed={seed:counts([n for r,n in zip(rows,lengths) if r['seed']==seed]) for seed in sorted(set(r['seed'] for r in rows))},
                rejected=sum('reject' in z for z in allsteps),j3=sum(z.get('j3',False) for z in allsteps),
                min_margin_rad=min(s['margin'] for s in allsteps),median_mm_rad=np.median([[s['mm'],s['rad']] for s in allsteps],axis=0).tolist())
if __name__=='__main__':
    p=Path(sys.argv[1])
    rows=list(map(json.loads,gzip.open(p/'config.jsonl.gz','rt')))
    assert len(rows)==270
    data={k+'_'+m:summary(rows,k,m) for k in ['old','new'] for m in ['ik','encode','round','candidate']}
    (p/'comparison.json').write_text(json.dumps(data,indent=1))
    for k,r in data.items():print(k,r['prefix'],r['rejected'],r['j3'])
