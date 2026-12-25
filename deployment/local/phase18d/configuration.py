"""Replay decoded D1 actions, without publishing. Integer alternatives are diagnostic only."""
import gzip, json, sys
from pathlib import Path
from multiprocessing import Pool
import numpy as np
from deployment.local.phase18d import offline as base
from deployment.local.phase1_trajectory import pose_error, strict
from deployment.local.phase1_adapter import NAMES, URDF
from workspace_analysis.retargeting.pipeline import retarget_offline

def solve(row):
    tr=base.tr
    chunk=dict(base.chunks[row["i"]],values=row["a"])
    assert chunk["request_id"]==row["id"]
    out=dict(obs=row["i"],seed=row["seed"],prompt=row["key"])
    for key,p in [('old',[498,764,14,218,498]),('new',[498,653,232,232,498])]:
        q=tr.q(p)
        res=retarget_offline(chunk,tr.ik,q,tr.fk(p),np.eye(4),mode='source_faithful')
        if key=='old':
            assert res['completed_steps']==row['n']
        steps=[]
        for s in res['steps']:
            k=s['ik']
            q=np.array(k['q_rad'])
            goal=np.array(s['target_goal_T'])
            z=dict(ik=k['accepted'],reason=k['failure_reason'],mm=k['position_residual_m']*1000,
                   rad=k['orientation_residual_rad'],margin=float(np.minimum(q-tr.a.limits[:,0],tr.a.limits[:,1]-q).min()))
            steps.append(z)
            if not z['ik']:break
            exact=tr.a.init+q/tr.a.scale
            try:
                nearest=tr.a.encode([q],names=NAMES,units='absolute_rad',model_sha=URDF)[0]
                z['pulse']=nearest.tolist()
            except ValueError as exc:
                z['reject']=str(exc)
                z['j3']=bool(not tr.a.limits[2,0]<=((round(exact[2])-tr.a.init[2])*tr.a.scale[2])<=tr.a.limits[2,1])
            for d in sorted({tuple(np.rint(exact).astype(int)+v) for v in np.vstack([np.zeros(5,int),np.eye(5,dtype=int),-np.eye(5,dtype=int)])},key=lambda v:(np.linalg.norm(exact-v),v)):
                try:
                    err=pose_error(goal,tr.fk(np.array(d)))
                except ValueError:continue
                if 'pulse' in z and list(d)==z['pulse']:z['round_err']=err
                if strict(err) and 'candidate' not in z:
                    z.update(candidate=list(map(int,d)),candidate_err=err)
            if 'round_err' not in z and 'pulse' in z:raise ValueError("missing roundtrip")
        out[key]=steps
    return out

if __name__=='__main__':
    root,source,out=map(Path,sys.argv[1:])
    rows=[x for x in map(json.loads,gzip.open(source,'rt')) if x['key'] in ['A'+str(i) for i in range(1,10)]]
    assert len(rows)==270
    with Pool(3,initializer=base.init,initargs=(root,)) as pool,gzip.open(out,'wt') as f:
        for i,r in enumerate(pool.imap(solve,rows)):
            f.write(json.dumps(r,allow_nan=False)+'\n')
            if i%30==0:print(i,flush=True)
