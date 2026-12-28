"""Offline full-pose endpoint candidates. No execution or physical clearance."""
import json
from pathlib import Path
import sys
import numpy as np
from deployment.local.phase14_taskspace import request, plan_case
from deployment.local.phase16g2_geometry import links


def screen(tr,p,focal_px=360.,depth_mm=220.):
    result={}
    for i,d in enumerate(([1,0,0],[-1,0,0],[0,0,1],[0,0,-1],[0,1,0],[0,-1,0]),1):
        for mm in (5,10,20,30):
            r=plan_case(tr,p,request('A',d,mm,steps=1))
            result[f'A{i}_{mm}']=r
            if not r['rows']:
                continue
            row=r['rows'][0]
            q=np.array(row['pulse'])
            row['delta_pulse']=q-p[:5]
            row['duration_candidate_s']=max(mm/5,row['duration_s'])
            row['delta_mm']=(np.array(row['rounded_fk'])-tr.fk(p))[:3,3]*1000
            # Optional first-order transverse scale, NOT a known camera projection.
            row['translation_only_px_scale']=np.linalg.norm(row['delta_mm'])*focal_px/depth_mm
            path=np.rint(np.linspace(p[:5],q,1+max(abs(q-p[:5])))).astype(int)
            row['joint_interpolation_fk_mm']=[tr.fk(a)[:3,3]*1000 for a in path]
            row['link_origin_bounds_mm']={}
            poses=[links(tr,a) for a in path]
            for link in poses[0]:
                if link=='R4':
                    continue
                x=np.array([pose[link] for pose in poses])
                row['link_origin_bounds_mm'][link]=[x.min(0),x.max(0)]
    return result


if __name__=='__main__':
    import deployment.local.phase17 as h
    h.setup()
    p=np.array(json.loads(sys.argv[1]))
    Path(sys.argv[2]).write_text(json.dumps(screen(h.tr,p),default=lambda x:x.tolist(),indent=2))
