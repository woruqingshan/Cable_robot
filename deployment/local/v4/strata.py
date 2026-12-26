"""D1 task descriptors; pair raw numeric actions to archived prefix data by exact keys."""
from .common import np,json,PRIVATE,perf_counter,save,replay
from workspace_analysis.retargeting.source_action import interpret_step
import gzip
from collections import defaultdict


def prefix(steps):
    for i,s in enumerate(steps):
        if not s['ik'] or 'round_err' not in s or s['round_err'][0]>.005 or s['round_err'][1]>.1:
            return i
    return len(steps)


if __name__=="__main__":
    start=perf_counter()
    with gzip.open(PRIVATE.parent/'history.gz','rt') as f:
        history={(r['obs'],r['prompt'],r['seed']):r for r in map(json.loads,f)}
    groups=defaultdict(list)
    for x in replay.records():
        key=x['i'],x['key'],x['seed']
        r=history.pop(key)
        steps=[interpret_step(a) for a in x['a']]
        d=np.array([s.translation_source_base_m for s in steps]).sum(0)
        rot=sum(np.linalg.norm(s.axis_angle_source_base_rad) for s in steps)
        axis=np.argmax(abs(d))
        features=dict(obs=key[0],language=key[1],seed=key[2],
                      direction=('+' if d[axis]>=0 else '-')+'XYZ'[axis],
                      net_mm_50=int(np.linalg.norm(d)*20),angular_path_025=int(rot*4))
        for k,v in features.items():
            groups[k,str(v)].append([prefix(r[n]) for n in ('old','new')])
    assert not history
    rows=[]
    for (k,v),h in sorted(groups.items()):
        h=np.array(h)
        rows.append(dict(feature=k,bin=v,n=len(h),old=h[:,0].mean(),new=h[:,1].mean(),
                         old10=sum(h[:,0]==10),new10=sum(h[:,1]==10)))
    save("strata",rows,dict(n=270),start,dict(translation="net mm //50",rotation="sum radians //0.25"))

