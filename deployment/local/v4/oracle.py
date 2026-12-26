"""Conditional one-decision oracle. Trace each local path with cached greedy tails."""
from functools import lru_cache
from multiprocessing import Pool
from scipy.spatial.distance import pdist
from deployment.local.phase20 import candidates
from .common import replay, actions, goals, pilot, ROOT, PRIVATE, np, json, perf_counter, save


def cost(c,q):
    return c["err"][0]/.005+c["err"][1]/.1+np.linalg.norm(c["q"]-q)


def evaluate(job):
    case,p,a = job
    start = perf_counter()
    tr = replay.tr
    targets = goals(tr.fk(p),a)

    @lru_cache(None)
    def expand(i,pulse):
        return candidates(tr,targets[i],tr.q(pulse),"local_optimal")[:2]

    @lru_cache(None)
    def tail(i,pulse):
        if i==len(targets):
            return [],"complete"
        pool,why = expand(i,pulse)
        if not pool:
            return [],why
        q = tr.q(pulse)
        best = min(pool,key=lambda c:cost(c,q))
        rest,end = tail(i+1,tuple(best["p"]))
        return [cost(best,q)]+rest,end

    rows,detail = [],[]
    pulse = tuple(p)
    for i,T in enumerate(targets):
        began = perf_counter()
        pool,why = expand(i,pulse)
        q = tr.q(pulse)
        frame = dict(i=i,p=pulse,q=q,target=T,valid=len(pool),options=[])
        detail.append(frame)
        if not pool:
            frame["failure"] = why
            break
        costs,poses = [],[]
        for c in pool:
            pose = tr.ik.tcp(c["q"])
            poses.append(pose[:3,3])
            rest,stop = tail(i+1,tuple(c["p"]))
            costs.append([cost(c,q)]+rest)
            frame["options"].append(dict(**c,T=pose,H=1+len(rest),stop=stop,
                                         fail_step=i+2+len(rest) if stop!="complete" else None))
        H = list(map(len,costs))
        def choose(k):
            return min(range(len(pool)),key=lambda j:(-min(k,H[j]),sum(costs[j][:k])))
        local = choose(1)
        pick = {str(k):choose(k) for k in (1,3,5,10)}
        pick["margin"] = min(range(len(pool)),key=lambda j:costs[j][0]-10*pool[j]["margin"])
        frame.update(selected=pick,nearest=0,oracle=int(np.argmax(H)))
        # Baseline nearest is first if accepted; otherwise no strict baseline continuation.
        sol = tr.ik.solve(T,q)
        nearest = np.rint(tr.a.init+np.array(sol.q_rad)/tr.a.scale)
        valid = np.array_equal(pool[0]["p"],nearest)
        frame["nearest"] = 0 if valid else None
        rows.append(dict(case=case,step=i+1,generated=11,valid=len(pool),
                         dq=max(pdist([c["q"] for c in pool]),default=0.),
                         mm=1000*max(pdist(poses),default=0.),low=min(H),oracle=max(H),
                         baseline=H[0] if valid else 0,local=H[local],K3=H[pick["3"]],K5=H[pick["5"]],
                         same3=int(local==pick["3"]),same5=int(local==pick["5"]),
                         regret=max(H)-H[local],seconds=perf_counter()-began))
        pulse = tuple(pool[local]["p"])
    # Exhaust all valid branches for the final two scheduled steps, when reached.
    def tree(i,p):
        if i==10:
            return 0
        return max((1+tree(i+1,tuple(c["p"])) for c in expand(i,p)[0]),default=0)
    exact = tree(8,detail[8]["p"]) if len(detail)>8 else None
    (PRIVATE/f"case{case}.json").write_text(json.dumps(detail,default=lambda x:x.tolist()))
    return rows,detail[-1].get("failure","complete"),exact,perf_counter()-start


if __name__=="__main__":
    start = perf_counter()
    jobs = [(p["pulse"],a) for p in pilot()[:2] for a in actions()[2:4]+actions()[6:]]
    with Pool(5,initializer=replay.init) as pool:
        res = pool.map(evaluate,[(i,*j) for i,j in enumerate(jobs)])
    rows = [r for group,_,_,_ in res for r in group]
    assert [len(g) for g,*_ in res]==[8,10,10,2,7,8,10,3,1,7]
    summary = {k:np.mean([r[k] for r in rows]) for k in ["valid","dq","mm","same3","same5","regret"]}
    summary.update(n=len(rows),different=sum(r["low"]!=r["oracle"] for r in rows),
                   gains=[g[0]["oracle"]-g[0]["baseline"] for g,*_ in res],
                   stops=[r[1] for r in res],exact_last_two=[r[2] for r in res],
                   p50p95=np.percentile([r["seconds"] for r in rows],[50,95]),cpu_jobs=sum(r[3] for r in res))
    save("oracle",rows,summary,start,dict(follow="local_optimal",pulse=1,workers=5))

