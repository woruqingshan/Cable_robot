"""Offline one-decision ablations. Fixed local tail and common candidate bank."""
from multiprocessing import Pool
from scipy.spatial.transform import Rotation
from deployment.local.phase1_trajectory import pose_error,strict
from deployment.local.phase20 import margin,metrics,plan
from .common import replay,actions,pilot,goals,save,perf_counter,np,PRIVATE,json
from .oracle import cost


def propose(tr,p,T,level,scale):
    q=tr.q(p)
    sol=tr.ik.solve(T,q)
    def rounded(s):
        return np.rint(tr.a.init+np.array(s.q_rad)/tr.a.scale).astype(int)
    center=rounded(sol)
    pulses=[center]
    calls=1
    if level=="L1":
        for d in np.eye(5,dtype=int):
            pulses.extend([center+scale*d,center-scale*d])
        for sign in [-1,1]:
            pulses.append(center+sign*scale*np.array([0,1,-1,0,0]))
    else:
        for j in range(6):
            for sign in [-1,1]:
                goal=T.copy()
                if j<3:
                    goal[j,3]+=sign*scale*.001
                else:
                    rv=np.eye(3)[j-3]*np.deg2rad(scale)*sign
                    goal[:3,:3]=Rotation.from_rotvec(rv).as_matrix()@T[:3,:3]
                s=tr.ik.solve(goal,q)
                calls+=1
                pulses.append(rounded(s))
    valid=[]
    for pulse in dict.fromkeys(map(tuple,pulses)):
        try:
            actual=tr.q(pulse)
        except ValueError:
            continue
        err=pose_error(T,tr.ik.tcp(actual))
        if strict(err):
            valid.append(dict(p=np.array(pulse),q=actual,err=err,margin=float(margin(actual,tr.a.limits).min()),
                              nearest=bool(np.array_equal(pulse,center))))
    return valid,calls


def rollout(tr,q,c,targets):
    from deployment.local.phase20 import candidates
    rows=[]
    ik=0
    begin=perf_counter()
    for i,T in enumerate(targets):
        if i:
            choices,why,_=candidates(tr,T,q,"local_optimal")
            ik+=1
            if not choices:
                return rows,why,ik,perf_counter()-begin
            c=min(choices,key=lambda x:cost(x,q))
        rows.append(dict(err=c["err"],q=c["q"],margin=c["margin"],cost=cost(c,q)))
        q=c["q"]
    return rows,"complete",ik,perf_counter()-begin


def diagnostics(tr,q,rows,goal):
    path=np.vstack([q]+[r["q"] for r in rows])
    error=np.array([r["err"] for r in rows])
    return dict(H=len(rows),mm=1000*error[:,0].mean(),rad=error[:,1].mean(),
                cumulative_mm=1000*error[:,0].sum(),terminal_mm=1000*pose_error(goal,tr.ik.tcp(path[-1]))[0],
                joint_distance=np.linalg.norm(np.diff(path,axis=0),axis=1).sum(),
                roughness=np.linalg.norm(np.diff(path,n=2,axis=0),axis=1).sum(),
                margin=min(r["margin"] for r in rows))


def run(job):
    case,p,a,level,scale=job
    tr=replay.tr
    p=np.array(p)
    q=tr.q(p)
    T=goals(tr.fk(p),a)
    start=perf_counter()
    pool,calls=propose(tr,p,T[0],level,scale)
    gen=perf_counter()-start
    assert pool and pool[0]["nearest"]
    tails=[rollout(tr,q,c,T) for c in pool]
    h=[len(t[0]) for t in tails]
    geom=[metrics(tr,c["p"],T[0][:3,3]-tr.fk(p)[:3,3]) for c in pool]
    picks={}
    for k in (1,3,5,10):
        picks[f"K{k}"]=min(range(len(pool)),key=lambda i:(-min(h[i],k),sum(x["cost"] for x in tails[i][0][:k])))
    picks["B0"]=0
    for key in ("M1","M2","M3"):
        picks[key]=max(range(len(pool)),key=lambda i:geom[i][key])
    # Two probes are independent of the five evaluation chunks.
    if scale==3:
        probes=actions()[:2]
        values=[sum(plan(tr,c["p"],goals(tr.fk(c["p"]),raw))["H"] for raw in probes) for c in pool]
        picks["M4"]=max(range(len(pool)),key=lambda i:values[i])
    total=perf_counter()-start
    results=[]
    for method,j in picks.items():
        seq,reason,_,_=tails[j]
        results.append(dict(case=case,level=level,scale=scale,method=method,index=j,
             generated=13,valid=len(pool),minH=min(h),oracle=max(h),failure=reason,
             gen_s=gen,bank_s=total,bank_ik_without_probes=calls+sum(t[2] for t in tails),
             **diagnostics(tr,q,seq,T[-1])))
    return results


if __name__=="__main__":
    start=perf_counter()
    base=[(p["pulse"],x) for p in pilot()[:2] for x in actions()[2:4]+actions()[6:]]
    jobs=[(i,p,x,l,s) for i,(p,x) in enumerate(base) for l in ("L1","L2")
          for s in ([1,2,3,5,8] if l=="L1" else [1,2,3,5])]
    with Pool(6,initializer=replay.init) as pool:
        results=pool.map(run,jobs,chunksize=1)
    (PRIVATE/"banks.json").write_text(json.dumps(results,default=lambda v:v.tolist()))
    table=[]
    for level,scale in sorted({(r[0]["level"],r[0]["scale"]) for r in results}):
        bank=[x for x in results if (x[0]["level"],x[0]["scale"])==(level,scale)]
        for rows in zip(*bank):
            h=np.array([r["H"] for r in rows])
            table.append(dict(level=level,scale=scale,method=rows[0]["method"],
                 **{k:round(float(np.mean([r[k] for r in rows])),6) for k in
                 ("H","valid","minH","oracle","mm","rad","cumulative_mm","terminal_mm",
                  "joint_distance","roughness","margin","gen_s","bank_s","bank_ik_without_probes")},
                 varied=sum(r["minH"]!=r["oracle"] for r in rows),
                 **{f"pass{i}":int(sum(h>=i)) for i in (1,3,5,10)}))
    times=[x[0]["bank_s"] for x in results]
    save("expand",table,dict(p50p95=np.percentile(times,[50,95]),worker_s=sum(times),
                            changes=sum(x[0]["H"]!=x[3]["H"] for x in results)),
         start,dict(n=10,workers=6,tail="local",k=[1,3,5,10],budget=13))

