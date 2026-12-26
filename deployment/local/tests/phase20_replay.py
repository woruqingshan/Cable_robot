"""Re-evaluate numeric D1 rows; no RPC decoding or live protocol acceptance."""
import gzip
import json
from pathlib import Path
import os
from multiprocessing import Pool
import numpy as np
from deployment.local.phase20 import goals, candidates, summarize
from deployment.local.tests.phase20_fixture import reference_rig
from workspace_analysis.retargeting.pipeline import target_goal


def init():
    global tr
    tr = reference_rig(os.environ['MODEL'],os.environ['VENDOR'])


def replay(row):
    output = {}
    for key,p in [('old',[498,764,14,218,498]),('new',[498,653,232,232,498])]:
        q = tr.q(p)
        src = tr.fk(p)
        h = dict(ik=0,round=0,candidate=0)
        for i,nxt in enumerate(goals(src,row['a'])):
            goal = target_goal(src,nxt,tr.ik.tcp(q),mode='source_faithful',
                               T_target_base_source_base=np.eye(4))
            choices,_,continuous = candidates(tr,goal,q,'local_optimal')
            if continuous is None:
                break
            h['ik'] += 1
            if choices and h['candidate']==i:
                h['candidate'] += 1
            nearest = np.rint(tr.a.init+continuous/tr.a.scale)
            if h['round']==i and any(np.array_equal(c['p'],nearest) for c in choices):
                h['round'] += 1
            q,src = continuous,nxt
        output[key] = h
    return output


def records():
    d = Path(os.environ['HISTDIR'])/'d1'
    with gzip.open(d/'rows.jsonl.gz','rt') as f:
        rows = [x for x in map(json.loads,f) if x['key'] in {f'A{i}' for i in range(1,10)}]
    assert len({(x['i'],x['seed'],x['key']) for x in rows})==len(rows)==270
    for x in rows:
        chunk = json.loads((d/f"chunk{x['i']}.json").read_text())
        assert x['id']==chunk['request_id'] and np.shape(x['a'])==(10,7)
    return rows


if __name__ == '__main__':
    with Pool(4,initializer=init) as pool:
        results = pool.map(replay,records())
    for k in ('old','new'):
        for m in ('ik','round','candidate'):
            print(k,m,[sum(r[k][m]>=n for r in results) for n in (1,3,5,6,10)])
    Path('docs/research/d1_prefix.json').write_text(json.dumps(results,separators=(',',':'))+'\n')
