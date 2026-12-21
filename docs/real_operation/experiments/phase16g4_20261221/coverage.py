import sys,json,numpy as np
from pathlib import Path
root=Path(sys.argv[1])
out={}
for name in 'CDEF':
 d=root/name
 if not (d/'metrics.json').exists(): continue
 m=json.load(open(d/'metrics.json'))[0]
 s=m['sent_ns']
 records=list(map(json.loads,(d/'sync.jsonl').open()))
 f=[r for r in records if r['kind']=='frame' and s<=r['t']<=s+8e9]
 pts=[r for r in f if (r.get('point') or {}).get('xyz') and r['point']['inliers']>=9 and abs(r['stamp']-r['depth_stamp'])<=50e6]
 if not pts:continue
 last=pts[-1]
 def mx(a): return round(max(np.diff(a),default=0)*1e-6,2)
 out[name]=dict(last_s=(last['t']-s)/1e9,uv=last['point']['uv'],last_inliers=last['point']['inliers'],n=len(f),n_valid=len(pts),lost=sum(r.get('point') is None for r in f),without_depth=sum(bool(r.get('point')) and not r['point'].get('xyz') for r in f),source_max_ms=mx([r['stamp'] for r in f]),arrival_max_ms=mx([r['t'] for r in f]),tail_ms=(f[-1]['t']-last['t'])/1e6)
print(out)
(root/'coverage.json').write_text(json.dumps(out,indent=1)+'\n')
