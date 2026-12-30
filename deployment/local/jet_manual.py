"""Interactive, supervised J1–J5 positioning through the existing ServoManager."""
import fcntl
import math
import json
import re
import select
import signal
import sys
import time
from pathlib import Path

import numpy as np

from deployment.local.jet_teach import target, preview, rig, parse_step
from deployment.local.phase1_supervised import (owner, require,
                                                active_graph, TOPIC, BUS)
from deployment.local.phase15_feedback import Stream
from deployment.local.phase15_suite import controller, guard_controller
from deployment.local.phase16g4_supervision import POLICY, raw_decision

HELP = ('MANUAL · P STATUS DUR AUTO|s STEP n SET id pulse ... SETALL p1 p2 p3 p4 p5 '
        'JOG 1+ POSE LIST/SAVE/SHOW/GOTO name STOP Q')
FOLDER = Path.home()/'.local/share/jet/poses'


CONFIG=json.loads(Path(__file__).with_name('jet_poses.json').read_text())
POSES=CONFIG['poses']


def goal(cmd, p, step, folder):
    parts = cmd.split()
    if parts[:2]==['SET','10']:
        require(len(parts)==3 and 500<=int(parts[2])<=550,'use standalone SET 10 500..550')
        return np.r_[p[:5],int(parts[2])]
    if parts[0] == 'SETALL':
        require(len(parts)==6, 'SETALL requires five pulses')
        q = np.array([int(x) for x in parts[1:]], dtype=int)
    elif parts[:2] in (['POSE','SAVE'], ['POSE','SHOW'], ['POSE','GOTO']):
        require(len(parts)==3 and re.fullmatch('[A-Z0-9_-]+',parts[2]), 'invalid pose name')
        path = folder/(parts[2]+'.json')
        preset=POSES.get(parts[2])
        if parts[1]=='SAVE':
            require(preset is None,'reserved project pose')
            with path.open('x') as f:
                json.dump(p[:5].tolist(),f)
            print('Saved',parts[2])
            return
        values = preset['arm'] if preset else json.loads(path.read_text())
        require(type(values) is list and len(values)==5 and all(type(i) is int for i in values),
                'invalid pose')
        q = np.array(values,dtype=int)
        if parts[1]=='SHOW':
            print(q)
            return
    else:
        require(parts[0]=='SET' or (parts[0]=='JOG' and len(parts)==2 and
                re.fullmatch('[1-5][+-]',parts[1])), 'unknown command')
        q = target(cmd,p,step)
    for j,v in enumerate(q,1):
        require(0<=v<=1000, f'J{j} pulse outside 0..1000')
    return q


def duration(delta,requested):
    require(.02<=requested<=30,'DUR AUTO or 0.02..30 s')
    # Round upward to an exactly representable ROS float and whole milliseconds.
    seconds=math.ceil(max(requested,delta/22)*8)/8
    require(seconds<=30,'more than 30 s at 22 Pulse/s; path not sent')
    return seconds


def plan(tr,p,q,dur):
    tr.q(p)
    for j,(lo,hi) in enumerate(tr.a.limits):
        angle=(int(q[j])-tr.a.init[j])*tr.a.scale[j]
        require(tr.a.low[j]<=q[j]<=tr.a.high[j] and lo<=angle<=hi,
                f'J{j+1} target exceeds limit')
    d = q-p[:len(q)]
    require(np.any(d),'no change')
    dur=duration(max(abs(d)),dur)
    view = preview(tr,p,q[:5],dur)
    require(view['xyz_mm'][0][2]>0, 'nominal endpoint below base plane')
    return dict(start=p.tolist(),pulse=q.tolist(),duration_s=dur,
                target_rad=tr.q(q).tolist(),urdf=tr.a.sha)


def anchor(rows, now):
    p = np.array([r[3:] for r in rows])
    require(p.shape==(3,6) and 0<=now-rows[-1][2]<POLICY.fresh_ns,'stale feedback')
    spread = np.ptp(p,axis=0)
    j = int(np.argmax(spread))
    require(spread[j]<=5,f'axis {j+1} moving or noisy: {p[:,j].tolist()}')
    return p[-1]


def check_paths(node,arm):
    active_graph(node,observe_bus=True)
    for topic in (TOPIC,BUS+'set_state'):
        infos=node.get_publishers_info_by_topic(topic)
        require(len(infos)==1 and infos[0].node_name==node.get_name(),
                'BUSY or publisher missing: '+topic)
    require(arm.servo_position_pub.get_subscription_count()==2 and
            arm.bus_state_pub.get_subscription_count()==1,'position or stop route missing')


def interrupt():
    if select.select([sys.stdin],[],[],0)[0]:
        line=sys.stdin.readline()
        if not line or line.strip().upper()=='Q':
            raise EOFError
        if line.strip().upper()=='STOP':
            raise RuntimeError('operator STOP')
        print('BUSY · discarded, use STOP or Q')


def move(node,arm,stream,tr,p,q,row,servo,seen,folder,*,audit=None):
    dur=row["duration_s"]
    bounds=np.column_stack((np.ceil(tr.a.low),np.floor(tr.a.high))).astype(int)
    grip=len(q)==6
    expected=[(10 if j==5 else j+1,int(v)) for j,v in enumerate(q) if v!=p[j]]
    start=stream.last[1]
    sent=False
    def check():
        interrupt()
        require(not (folder/'STOP').exists(),'STOP file')
        guard_controller(servo)
        check_paths(node,arm)
        for group in seen:
            require(len(group)<=int(sent) and all(
                unit=='pulse' and msg==expected and abs(seconds-dur)<1e-5
                for unit,msg,seconds in group),'external or mismatched command')
    delta=q-p[:len(q)]
    prior=None
    tail=[]
    check()
    print('Before',p,'target',q,'seconds',dur,flush=True)
    # Include final graph checks and terminal I/O in the dispatch budget.
    require(0<=time.monotonic_ns()-start<=POLICY.fresh_ns,'stale start')
    if "expires_monotonic_s" in row:
        require(time.monotonic()<row["expires_monotonic_s"],"expired chunk")
    try:
        arm.move_joint(dict(expected),dur)
        sent=True
        t=time.monotonic_ns()
        if audit:
            audit("sent",t,p)
        print('SENT · moving, STOP to interrupt',flush=True)
        last=start
        confirmed=False
        while time.monotonic_ns()-t < (dur+1.5)*1e9:
            check()
            x,end=stream.sample(max(last,t),lambda *a,**kw:None)
            require(0<end-last<=POLICY.gap_ns,'feedback gap')
            last=end
            if audit:
                audit("feedback",end,x)
            check()
            if not confirmed and all(len(g)==1 for g in seen):
                confirmed=True
                print('ECHO + FORWARDED · bus delivery not acknowledged',flush=True)
            require(confirmed or end-t<500_000_000,'missing echo or forwarding')
            if grip:
                travel=x[5]-p[5]
                require(max(abs(x[:5]-p[:5]))<=POLICY.gripper and
                        -3<=travel*np.sign(delta[5])<=abs(delta[5])+5,'gripper path')
            else:
                decision=raw_decision(p,q,x,bounds,prior)
                require(not decision['stop'],decision.get('reason'))
                u=np.clip(np.dot(x[:5]-p[:5],delta)/np.dot(delta,delta),0,1)
                require(max(abs(x[:5]-p[:5]-u*delta))<=POLICY.path_pulse,'outside joint path')
            require(tr.fk(x)[:3,3][2]>0,'base plane')
            prior=x
            if end-t>=(dur+.3)*1e9:
                tail.append(x)
                if len(tail)==5:
                    require(confirmed,'missing echo or forwarding')
                    spread=np.ptp(tail,axis=0)
                    residual=q-x[:len(q)]
                    print('Elapsed',round((end-t)/1e9,3),'actual',x,'residual',residual,'range',spread)
                    require(max(spread)<=POLICY.excursion,'motion end uncertain')
                    require(max(abs(residual))<=POLICY.path_pulse,'large tracking error')
                    for d,moved in zip(delta,x-p):
                        require(abs(d)<POLICY.stall_delta or moved*np.sign(d)>=POLICY.stall_progress,
                                'no response')
                    print('ENDED with residual' if np.any(residual) else 'ENDED on target')
                    return x
        raise TimeoutError('motion end unconfirmed')
    except BaseException:
        if grip:
            arm.stop_arm(gripper_only=True)
        else:
            arm.stop_arm()
        print('STOP requested · physical stop unconfirmed',flush=True)
        raise


def session(node,tr,arm,seen,folder,startup=None):
    dur,step=3.,10
    print(HELP)
    print('Clear the whole path. STOP is a software request. Keep power disconnect accessible.')
    while True:
        cmd='POSE GOTO '+startup if startup else ' '.join(input('teach-manual> ').upper().split())
        if not cmd or cmd=='HELP':
            print(HELP)
            continue
        if cmd=='Q':
            return
        if cmd=='STOP':
            print('Idle · no active manual request')
            continue
        try:
            if cmd.startswith('DUR '):
                requested=.02 if cmd=='DUR AUTO' else float(cmd.split(maxsplit=1)[1])
                duration(0,requested)
                dur=requested
                print('DUR','AUTO' if cmd=='DUR AUTO' else dur)
                continue
            if cmd.startswith('STEP '):
                step=parse_step(cmd)
                print('STEP',step)
                continue
            if cmd=='POSE LIST':
                print(sorted(set(POSES) | {x.stem for x in folder.glob('*.json')}))
                continue
            identity=owner()
            require(identity[3].startswith('idc-vendor-feedback-full-'),'1208 required')
            servo=controller()
            for group in seen:
                group.clear()
            stream=Stream(node)
            try:
                rows=[stream.next(timeout=5),stream.next(),stream.next()]
                now=time.monotonic_ns()
                check_paths(node,arm)
                require(not any(seen),'external command while idle')
                if cmd in ('P','STATUS'):
                    p=np.array(rows[-1][3:])
                    print('MANUAL idle 1208',identity[0],'ServoManager',servo[0],
                          'age_ms',round((now-rows[-1][2])/1e6,1),'Pulse',p,
                          'rad',tr.q(p),'DUR',dur,'STEP',step)
                    continue
                p=anchor(rows,now)
                q=goal(cmd,p,step,folder)
                if q is None:
                    continue
                if startup:
                    if max(abs(q-p[:5]))<=10:
                        print('Already near',startup,p,'· no command')
                        return
                    factory=np.array(POSES['FACTORY']['arm'])
                    at_factory=np.all(abs(p[:5]-factory)<=[45,12,12,12,12])
                    at_b=max(abs(p[:5]-POSES['B']['arm']))<=12
                    require(at_factory or at_b,'unreviewed startup pose; inspect and use manual mode')
                require(sys.stdin.isatty(),'live terminal required')
                row=plan(tr,p,q,dur)
                try:
                    move(node,arm,stream,tr,p,q,row,servo,seen,folder)
                    if startup:
                        return
                except Exception as exc:
                    if startup:
                        raise
                    print('HALT',exc,'· session closed, inspect before resuming')
                    return
            finally:
                stream.close()
        except (ValueError,RuntimeError,OverflowError,TimeoutError,OSError) as exc:
            if startup:
                raise
            print('REJECTED',exc)


def run(startup=None, *, supervised=None):
    import rclpy
    from rclpy.signals import SignalHandlerOptions
    from cable_robot_control.arm_interface import ArmInterface
    from cable_robot_control.safety import ArmLimits
    from servo_controller_msgs.msg import ServosPosition
    from ros_robot_controller_msgs.msg import ServosPosition as BusPosition
    FOLDER.mkdir(mode=0o700,parents=True,exist_ok=True)
    lock=(FOLDER/'manual.lock').open('a')
    try:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
    except BlockingIOError:
        raise SystemExit('BUSY another manual session')
    tr=rig()
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node=rclpy.create_node('jet_manual')
    def cancel(*_):
        raise KeyboardInterrupt
    for sig in (signal.SIGTERM,signal.SIGINT,signal.SIGHUP):
        signal.signal(sig,cancel)
    try:
        seen=[[],[]]
        for typ,topic,group in zip((ServosPosition,BusPosition),(TOPIC,BUS+'set_position'),seen):
            def capture(msg,buf=group):
                buf.append((getattr(msg,'position_unit','pulse'),
                            [(x.id,x.position) for x in msg.position],msg.duration))
            node.create_subscription(typ,topic,capture,10)
        arm=ArmInterface(node,ArmLimits([1,2,3,4,5],10),topic_timeout_sec=.12)
        # Discover both paths once before acquiring the dispatch anchor.
        deadline=time.monotonic()+5
        while True:
            rclpy.spin_once(node,timeout_sec=.05)
            try:
                check_paths(node,arm)
                break
            except ValueError:
                if time.monotonic()>=deadline:
                    raise
        if supervised is None:
            session(node,tr,arm,seen,FOLDER,startup)
        else:
            require(startup is None, "cannot combine startup and supervised motion")
            supervised(node,tr,arm,seen)
    except (KeyboardInterrupt,EOFError):
        if startup:
            raise SystemExit('startup interrupted')
        print('Session closed')
    finally:
        node.destroy_node()
        rclpy.shutdown()
        lock.close()
