from deployment.local.analyze_phase16g3 import figures
import sys,json
from pathlib import Path
p=Path(sys.argv[1])
all_rows=[]
for g in 'CDEF':
 f=p/g/'metrics.json'
 if not f.exists(): continue
 for x in json.load(f.open()):
  if 'actual_delta' not in x: print(g,'not measured');continue
  all_rows.append(x)
  print(g,x['stage'],*[x.get(k) for k in ('start_pulse','target_pulse','actual_end_pulse','actual_delta','completion_ratio','nominal_mm','housing_mm','valid_frames','frames','max_valid_gap_ms','outcomes')])
figures(all_rows,p)
