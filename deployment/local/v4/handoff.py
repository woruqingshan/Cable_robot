"""Synthetic free-space targets; compare task completion, never VLA tracking H."""
from multiprocessing import Pool
from scipy.spatial.transform import Rotation
from deployment.local.phase20 import plan
from deployment.local.phase1_trajectory import pose_error
from .common import np,replay,save,perf_counter,pilot,PRIVATE,json


def paths(A,B):
    rv=Rotation.from_matrix(B[:3,:3]@A[:3,:3].T).as_rotvec()
    for mode in ("direct","height","orientation","progressive","low","high"):
        seq=[]
        for t in np.arange(1,11)/10:
            T=A.copy()
            u=t
            if mode=="direct":
                u=max(0.,5*t-4)
            if mode=="orientation":
                u=min(1.,t*3)
            T[:3,:3]=Rotation.from_rotvec(rv*u).as_matrix()@A[:3,:3]
            offset=B[:3,3]-A[:3,3]
            f=np.full(3,t)
            if mode=="height":
                f[:2]=max(0.,(t-.4)/.6)
                f[2]=min(1.,t/.4)
            T[:3,3]+=f*offset
            if mode in ("low","high"):
                T[2,3]+=(1 if mode=="high" else -1)*.004*np.sin(np.pi*t)
            seq.append(T)
        seq[-1]=B
        yield mode,seq


def trial(job):
    i,p,hard=job
    tr=replay.tr
    A=tr.fk(p)
    B=tr.fk(p+np.array([12,-40,45,-55,0] if hard else [3,-12,18,-14,0]))
    budget=.09
    suffix=np.tile(B,(5,1,1))
    suffix[:,0,3]+=np.arange(1,6)*.002
    rows=[]
    options=list(paths(A,B))
    if hard:
        suffix[:,0,3]+=np.arange(1,6)*.004
        for d in [-.003,.003]:
            candidate=B.copy()
            candidate[0,3]+=d
            options.append((f"handoff{d}",dict(paths(A,candidate))["progressive"]))
    for mode,seq in options:
        t=perf_counter()
        result=plan(tr,p,seq)
        points=[A]+[tr.fk(s["pulse"]) for s in result["steps"]]
        length=sum(pose_error(b,a)[0] for a,b in zip(points,points[1:]))
        ok=result["H"]==10 and length<=budget
        err=pose_error(B,points[-1])
        ok=ok and err[0]<=.005 and err[1]<=.1
        approach=perf_counter()-t
        h=plan(tr,np.array(result["steps"][-1]["pulse"]),suffix)["H"] if ok else 0
        rows.append(dict(case=i,mode=mode,ok=int(ok),path_mm=length*1000,
                         final_mm=err[0]*1000,final_rad=err[1],suffix=h,
                         steps=result["H"],reason=result["failure"] or ("budget" if not ok else ""),
                         joint=result["joint_path"],approach=approach,seconds=perf_counter()-t))
    for key in ("local","future"):
        best=min(rows[:len(options)],key=lambda r:(-r["ok"],-r["suffix"] if key=="future" else 0,
                                       -r["steps"],r["path_mm"]))
        rows.append(dict(best,mode=key,seconds=sum(r['seconds' if key=='future' else 'approach'] for r in rows[:len(options)])))
    return rows


if __name__=="__main__":
    import sys
    hard="--stress" in sys.argv
    start=perf_counter()
    ps=[np.array(json.loads((PRIVATE/f"region{r}_{i}.json").read_text())["pulse"])
        for r in (18,36,60,100) for i in range(6)]
    with Pool(6,initializer=replay.init) as pool:
        groups=pool.map(trial,[(i,p,hard) for i,p in enumerate(ps)])
    summary={g[0]["mode"]:[sum(r["ok"] for r in g),sum(r["suffix"] for r in g),
                          sum(r["suffix"]==5 for r in g)] for g in zip(*groups)}
    save("stress" if hard else "handoff",[r for g in groups for r in g],summary,start,
         dict(n=24,budget_m=.09,steps=10,suffix_mm=30 if hard else 10,hard=hard))

