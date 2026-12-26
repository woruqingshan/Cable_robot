"""Measure actual first decision. Full rollouts used only in expand, not for timing."""
from multiprocessing import Pool
from .common import replay, actions, pilot, perf_counter, goals, save, np
from .expand import propose,rollout


def trial(job):
    p,a,level,k=job
    tr=replay.tr
    T=goals(tr.fk(p),a)
    q=tr.q(p)
    start=perf_counter()
    cs,calls=propose(tr,p,T[0],level,5 if level=="L1" else 2)
    gen=perf_counter()-start
    tails=[rollout(tr,q,c,T[:k]) for c in cs]
    key=lambda r:(-len(r[0]),sum(t["cost"] for t in r[0]))
    chosen=min(tails,key=key)
    return dict(k=k,level=level,n=len(cs),gen=gen,latency=perf_counter()-start,
                ik=calls+sum(t[2] for t in tails),usable=len(chosen[0]))


if __name__=="__main__":
    start=perf_counter()
    a=actions()
    jobs=[(p["pulse"],x,l,k) for p in pilot()[:2] for x in a[2:4]+a[6:]
          for l in ("L1","L2") for k in (1,3,5,10)]
    with Pool(6,initializer=replay.init) as pool:
        rows=pool.map(trial,jobs,chunksize=1)
    summary={}
    for l in ("L1","L2"):
        for k in (1,3,5,10):
            g=[r for r in rows if r["k"]==k and r["level"]==l]
            summary[l+"_"+str(k)]=dict(p50p95=np.percentile([r["latency"] for r in g],[50,95]),
                                       mean_ik=np.mean([r["ik"] for r in g]))
    summary["jobs_s"]=sum(r["latency"] for r in rows)
    save("timing",rows,summary,start,dict(workers=6,candidate_budget=13,L1=5,L2=2))

