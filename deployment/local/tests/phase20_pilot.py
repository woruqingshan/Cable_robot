"""Small paired fixed-target pilot on archived decoded D1 actions."""
import json
from pathlib import Path
from multiprocessing import Pool
import numpy as np
from deployment.local.tests import phase20_replay as replay
from deployment.local.phase20 import configurations, metrics, plan, goals, associations, summarize


def evaluate(job):
    p,actions,mode,k,absolute = job
    tr = replay.tr
    start = tr.fk(p) if absolute is None else absolute
    return plan(tr,p,goals(start,actions),mode,k)


if __name__=='__main__':
    replay.init()
    tr = replay.tr
    center = np.array([498,653,232,232,498])
    ps = configurations(tr,center,50,26,specified=[center])
    rows = replay.records()
    a = [next(x['a'] for x in rows if x['i']==i and x['key']==key and x['seed']==seed)
         for i,key,seed in [(0,'A1',7),(0,'A2',7),(1,'A3',19),(2,'A4',41),(2,'A7',19),(1,'A8',41),(1,'A5',7),(2,'A6',7),(1,'A9',19)]]
    jobs = [(p,x,'baseline',1,None) for p in ps for x in a]
    absolute = [(p,a[2],'baseline',1,tr.fk(center)) for p in ps]
    poses = [tr.fk(p) for p in ps]
    from deployment.local.phase1_trajectory import pose_error
    pairs = [(i,j) for i in range(len(ps)) for j in range(i)
             if pose_error(poses[i],poses[j])[0]<=.005 and pose_error(poses[i],poses[j])[1]<=.10]
    policies = [('baseline',1),('local_optimal',1),('joint_margin',1),
                ('future_aware',1),('future_aware',3),('future_aware',5)]
    with Pool(4,initializer=replay.init) as pool:
        baseline = pool.map(evaluate,jobs,chunksize=3)
        fixed = pool.map(evaluate,absolute,chunksize=3)
        data = []
        for i,p in enumerate(ps):
            m = metrics(tr,p,np.array([1.,0.,0.]))
            h = [r['H'] for r in baseline[i*9:i*9+9]]
            m.update(probe=sum(h[:2])/2,holdout=sum(h[2:])/7,H=h)
            data.append(m)
        out = dict(relative=summarize(baseline),absolute=summarize(fixed),matched=pairs,
                   rho=associations(data),configurations=data)
        print(out['rho'],out['relative'],out['absolute'],len(pairs),flush=True)
        Path('docs/research/pilot.json').write_text(json.dumps(out,allow_nan=False)+'\n')
        scores = {}
        for mode,k in policies:
            r = pool.map(evaluate,[(p,x,mode,k,None) for p in ps[:2] for x in a[2:4]+a[6:]],chunksize=1)
            scores[mode+str(k)] = dict(summary=summarize(r),runs=r)
            print(mode,k,[t['H'] for t in r],flush=True)
        Path('docs/research/prefix_comparison.json').write_text(json.dumps(scores,allow_nan=False)+'\n')
