"""Local read-only Teach preview. No publisher, serial port, or command token."""
import json
import re
import time
from pathlib import Path
import numpy as np
from cable_robot_control.teach_commands import parse_jog,parse_duration,parse_step
from deployment.local.phase1_supervised import owner,require
from deployment.local.phase15_feedback import Stream
from deployment.local.phase15_suite import controller
from deployment.local.analyze_phase12_drift import rig
from deployment.local.phase14_taskspace import margins

HELP="P STATUS HELP DUR seconds STEP pulse PREVIEW SET id pulse ... JOG 1+ POSE LIST/SHOW/SAVE/PREVIEW name STOP Q · PREVIEW ONLY"

def target(s,p,step):
    cmd=s.removeprefix('PREVIEW ').removeprefix('JOG ')
    q=p[:5].copy()
    jog=parse_jog(cmd)
    if jog:
        j,d=jog
        require(j in range(1,6),'gripper disabled')
        q[j-1]+=step*d
    else:
        parts=cmd.split()
        require(len(parts)>=3 and parts[0]=='SET' and len(parts)%2==1,'SET id pulse ...')
        ids=list(map(int,parts[1::2]))
        require(len(set(ids))==len(ids) and set(ids)<=set(range(1,6)),'duplicate or unsupported axis')
        for i,v in zip(ids,parts[2::2]):q[i-1]=int(v)
    return q

def preview(tr,p,q,duration):
    n=int(max(abs(q-p[:5])))
    require(n<=22*duration,'speed outside existing 22 Pulse/s bound')
    pts=np.rint(np.linspace(p[:5],q,n+1)).astype(int)
    xyz=np.array([tr.fk(a)[:3,3]*1000 for a in pts])
    return dict(target=q.tolist(),duration=duration,xyz_mm=[xyz.min(0).tolist(),xyz.max(0).tolist()],
                margins=margins(tr,q),collision='NOT_VALIDATED',published=False)

def main():
    import sys
    if sys.argv[1:]==['--manual']:
        from deployment.local.jet_manual import run
        return run()
    if len(sys.argv)>1:
        raise SystemExit("usage: jet teach [--manual]")
    import rclpy
    from deployment.local.phase1_supervised import TOPIC
    tr=rig()
    rclpy.init()
    node=rclpy.create_node('jet_teach_observe')
    folder=Path.home()/'.local/share/jet/poses'
    folder.mkdir(mode=0o700,parents=True,exist_ok=True)
    dur,step,locked=3.,10,False
    print(HELP)
    try:
        while True:
            try:
                s=input('teach-preview> ').upper().strip()
                if s=='Q':break
                if s in ('HELP',''):print(HELP);continue
                if s=='AUTH':print('No motion backend enabled');continue
                if s=='STOP':locked=True;print('Local preview locked. No hardware stop sent.');continue
                if s.startswith('DUR '):dur=parse_duration(s);print(dur);continue
                if s.startswith('STEP '):step=parse_step(s);print(step);continue
                if s=='POSE LIST':print([x.stem for x in folder.glob('*.json')]);continue
                identity=owner()
                require(identity[3].startswith('idc-vendor-feedback-full-'),'enhanced driver required')
                servo=controller()
                stream=Stream(node)
                try:
                    rows=[stream.next(timeout=5)]+[stream.next() for _ in range(4)]
                finally:stream.close()
                age=(time.monotonic_ns()-rows[-1][2])/1e6
                require(0<=age<300,'stale')
                p=np.array(rows[-1][3:])
                print('1208 PID',identity[0],'ServoManager',servo[0],'age_ms',round(age,1),'pulse',p,'rad',tr.q(p),'DUR',dur,'STEP',step,'motion disabled','locked',locked)
                if s in ('P','STATUS'):continue
                require(not locked and node.count_publishers(TOPIC)==0,'locked or other controller')
                require(np.max(np.ptp(np.array(rows)[:,3:],axis=0))<=2,'unstable')
                if s.startswith('POSE '):
                    _,op,name=s.split()
                    require(re.fullmatch('[A-Z0-9_-]+',name),'invalid name')
                    path=folder/(name+'.json')
                    if op=='SAVE':
                        with path.open('x') as f:json.dump(p[:5].tolist(),f)
                        continue
                    require(op in ('SHOW','PREVIEW'),'unknown pose command')
                    q=np.array(json.loads(path.read_text()))
                    require(q.shape==(5,) and q.dtype.kind=='i' and np.all((q>=0)&(q<=1000)),'invalid pose')
                    if op=='SHOW':print(q);continue
                else:q=target(s,p,step)
                print(preview(tr,p,q,dur))
            except (ValueError,RuntimeError,OverflowError,TimeoutError,OSError) as e:print('REJECTED',e)
            except EOFError:break
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__=='__main__':main()
