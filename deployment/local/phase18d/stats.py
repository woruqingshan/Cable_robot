"""Paired within-frame comparisons. Replicates are one scene."""
import itertools,json,gzip,sys
from pathlib import Path
from collections import Counter
import numpy as np

def stats(a):
    a=np.asarray(a)
    return np.round([a.mean(),a.std(),*np.percentile(a,[25,50,75])],6).tolist()

def diff(x,y):
    a=np.array(x['a'])-np.array(y['a'])
    out={}
    for k,b in zip(['all','xyz','rot','grip'],[a,a[:,:3],a[:,3:6],a[:,6]]):
        out[k+'_l1']=abs(b).sum()
        out[k+'_l2']=np.linalg.norm(b)
    u,v=(np.array(z['path'][-1][:3]) for z in [x,y])
    out['endpoint_mm']=np.linalg.norm(u-v)
    out['angle_deg']=np.degrees(np.arccos(np.clip(u@v/max(1e-12,np.linalg.norm(u)*np.linalg.norm(v)),-1,1)))
    return out

def summarize(rows):
    index={(x['i'],x['seed'],x['key']):x for x in rows}
    keys=sorted(set(x['key'] for x in rows))
    seeds=sorted(set(x['seed'] for x in rows))
    assert len(rows)==len(index)==3*10*47 and len(seeds)==10
    for s in seeds:
        assert len({x['noise_sha'] for x in rows if x['seed']==s})==1
    def pairs(k,l):
        return [(index[i,s,k],index[i,s,l]) for i in range(3) for s in seeds]
    def compare(ps):
        ds=[diff(x,y) for x,y in ps]
        return {k:stats([z[k] for z in ds]) for k in ds[0]}
    contrasts={}
    for k in keys:
        if '.' in k: contrasts[k]=compare(pairs(k,k.split('.')[0]))
    for suffix in ('','.crop0','.crop1'):
        for k,l in itertools.combinations(['A1','A2','A3','A7','A8'],2):
            contrasts[k+'-'+l+suffix]=compare(pairs(k+suffix,l+suffix))
    for k in ['A1','A3','Y']:
        for c in ['0','1']:
            prefix=k+'.'+c+'.'
            target=[diff(*v)['xyz_l2'] for v in pairs(k,prefix+'target')]
            for j in ['other','background']:
                delta=np.subtract(target,[diff(*v)['xyz_l2'] for v in pairs(k,prefix+j)])
                contrasts[prefix+'target_minus_'+j]=dict(delta=stats(delta),wins=int(sum(delta>0)))
    for group in [['A1','B1','B2'],['A3','A5','B3']]:
        contrasts['within_'+group[0]]=compare([t for k,l in itertools.combinations(group,2) for t in pairs(k,l)])
    contrasts['seed']=compare([(index[i,s,k],index[i,t,k]) for k in ['A1','A2','A3'] for i in range(3) for s,t in itertools.combinations(seeds,2)])
    contrasts['repeat']=compare(pairs('A1','repeat'))
    rates={}
    for k in keys+['A_all']:
        xs=[x for x in rows if (x['key']==k or (k=='A_all' and x['key'].startswith('A') and '.' not in x['key']))]
        ends=np.array([x['path'] for x in xs])
        fail=[x['ik'][-1] for x in xs if x['n']<10]
        rates[k]=dict(n=len(xs),passes=[sum(x['n']>=h for x in xs) for h in [1,3,5,6,10]],
            reasons=Counter(x['reason'] for x in fail),
            errors={q:stats([x[q] for x in fail]) for q in ['mm','rad']} if fail else {},
            mean=ends.mean(0).tolist(),sd=ends.std(0).tolist())
    return dict(contrasts=contrasts,rates=rates)
if __name__=='__main__':
    d=Path(sys.argv[1])
    result=summarize(list(map(json.loads,gzip.open(d/'rows.jsonl.gz','rt'))))
    (d/'summary.json').write_text(json.dumps(result,indent=1,allow_nan=False))
