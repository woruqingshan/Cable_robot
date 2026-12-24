"""Summarize three private transport batches from a run root."""
import json,sys
from pathlib import Path
from collections import Counter
import numpy as np
r,d=map(Path,sys.argv[1:])
report={}
for name in ('first','full','.'):
 p=r/name
 observations=list(p.glob('live/run*/observation_*.json'))
 meta=list(p.glob('live/run*/metrics.json'))
 rows=list(map(json.loads,(p/'live.jsonl').read_text().splitlines()))
 ok=[x for x in rows if 'chunk' in x]
 c=Counter(x['error'] for x in rows if 'error' in x)
 err=Counter(e.get('observation_error','other') for e in json.loads(meta[0].read_text())['errors']) if meta else None
 times={k:np.percentile([(x if k in x else x['record'])[k]*1000 for x in ok],[50,95,100]).round(2).tolist() for k in ('encoding','server','pre','gpu','post','rtt','e2e')}
 num=sum(len(json.loads(o.read_text())['images'])==2 for o in observations)
 data=dict(captured=len(observations),paired=num,success=len(ok),errors=c,unreturned=len(observations)-len(rows),capture_errors=err,ms=times)
 print(name,data)
 report[name]=data
(d/'transport.json').write_text(json.dumps(report,indent=1))
replay=list(map(json.loads,(r/'replay.jsonl').read_text().splitlines()))
x=replay[-1]
(d/'replay.json').write_text(json.dumps(dict(record=x['record'],action=x['chunk']['values'],rtt=x['rtt'],id=x['id'],policy=x['chunk']['policy']),indent=1))
