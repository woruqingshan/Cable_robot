"""Read-only live sample. Supply independently verified camera serial and setup ID."""
from pathlib import Path
import argparse, time, json, os, subprocess
import numpy as np
from deployment.local.phase16i_analysis import endpoint
from deployment.local.analyze_phase12_drift import rig
from deployment.local.phase16g2_geometry import links
from deployment.local.phase1_supervised import require

def capture(tag_dir,split,serial,setup):
    import rclpy
    from deployment.local.phase15_feedback import Stream
    rclpy.init()
    node=rclpy.create_node("phase17b_readonly")
    try:
        stream=Stream(node)
        stream.next(timeout=5)
        cutoff=time.monotonic_ns()
        buf=[]
        while time.monotonic_ns()-cutoff<3000000000:
            buf.append(stream.next())
        finish=time.monotonic_ns()
    finally:
        node.destroy_node()
        rclpy.shutdown()
    def rows(file):
        with file.open('rb') as f:
            f.seek(max(0,file.stat().st_size-600000))
            if f.tell():f.readline()
            return [json.loads(l) for l in f if l.endswith(b'\n')]
    frames=[x for x in rows(tag_dir/'tag.jsonl') if cutoff<=x['t']<=finish]
    pulses=np.array(buf)
    require(len(pulses)>=20 and len(frames)>=20 and np.all(np.diff(pulses[:,0])==1),'coverage')
    span=np.ptp(pulses[:,3:],axis=0)
    require(np.max(span)<=3,'not stationary: '+str(span.tolist()))
    nearest=[np.argmin(abs(pulses[:,2]-r['t'])) for r in frames]
    sync=[(r,pulses[i]) for r,i in zip(frames,nearest) if abs(r['t']-pulses[i,2])<=100000000]
    tr=rig()
    pos,rot,counts=endpoint([r for r,p in sync])
    q=np.rint(np.median([p[3:] for r,p in sync],axis=0)).astype(int)
    L=links(tr,q)
    def T(R,t):
        a=np.eye(4);a[:3,:3]=R;a[:3,3]=t/1000
        return a.tolist()
    return dict(id=str(time.time_ns()),serial=serial,setup=setup,split=split,pulse=q.tolist(),
       robot=T(L['R4'],L['link4']),tag=T(rot.as_matrix(),pos),counts=counts,
       camera=json.loads((tag_dir/'info.json').read_text()),resolution=[640,360],
       marker=['36h11',0,.024],revision=subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip(),
       pairs=[[r['t'],int(p[2])] for r,p in sync])

if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('file',type=Path)
    parser.add_argument('serial')
    parser.add_argument('setup')
    parser.add_argument('split',choices=['CALIBRATION','VALIDATION','MOTION_EVALUATION'])
    a=parser.parse_args()
    root=Path(os.environ['TAG_RUN'])
    sample=capture(root,a.split,a.serial,a.setup)
    data=json.loads(a.file.read_text()) if a.file.exists() else []
    require(all(all(x[k]==sample[k] for k in ('serial','setup','camera','marker','resolution')) for x in data),'changed camera or setup')
    a.file.write_text(json.dumps(data+[sample],indent=1))
