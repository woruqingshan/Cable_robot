"""Interactive, supervised J1–J5 positioning through the existing ServoManager."""
import fcntl
import json
import re
import select
import signal
import sys
import time
from pathlib import Path

import numpy as np

from deployment.local.jet_teach import target, preview, rig, parse_duration, parse_step
from deployment.local.phase1_supervised import (owner, require, execute_segment,
                                                active_graph, TOPIC, BUS)
from deployment.local.phase15_feedback import Stream
from deployment.local.phase15_suite import controller, guard_controller
from deployment.local.phase1_trajectory import classify, pose_error
from deployment.local.phase16g4_supervision import POLICY

HELP = ('MANUAL · P STATUS DUR s STEP n SET id pulse ... SETALL p1 p2 p3 p4 p5 '
        'JOG 1+ POSE LIST/SAVE/SHOW/GOTO name STOP Q')
FOLDER = Path.home()/'.local/share/jet/poses'


def goal(cmd, p, step, folder):
    parts = cmd.split()
    if parts[0] == 'SETALL':
        require(len(parts)==6, 'SETALL requires five pulses')
        q = np.array([int(x) for x in parts[1:]], dtype=int)
    elif parts[:2] in (['POSE','SAVE'], ['POSE','SHOW'], ['POSE','GOTO']):
        require(len(parts)==3 and re.fullmatch('[A-Z0-9_-]+',parts[2]), 'invalid pose name')
        path = folder/(parts[2]+'.json')
        if parts[1]=='SAVE':
            with path.open('x') as f:
                json.dump(p[:5].tolist(),f)
            print('Saved',parts[2])
            return
        values = json.loads(path.read_text())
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


def plan(tr,p,q,dur):
    tr.q(p)
    for j,(lo,hi) in enumerate(tr.a.limits):
        angle=(int(q[j])-tr.a.init[j])*tr.a.scale[j]
        require(tr.a.low[j]<=q[j]<=tr.a.high[j] and lo<=angle<=hi,
                f'J{j+1} target exceeds limit')
    d = q-p[:5]
    require(np.any(d),'no change')
    require(.02<=dur<=5,'duration outside manual range')
    view = preview(tr,p,q,dur)
    require(view['xyz_mm'][0][2]>0, 'nominal endpoint below base plane')
    return dict(start=p.tolist(),pulse=q.tolist(),duration_s=dur,
                target_rad=tr.q(q).tolist(),urdf=tr.a.sha)


def anchor(rows, now):
    p = np.array([r[3:] for r in rows])
    require(p.shape==(3,6) and 0<=now-rows[-1][2]<POLICY.fresh_ns,'stale feedback')
    spread = np.ptp(p,axis=0)
    j = int(np.argmax(spread))
    require(spread[j]<=3,f'axis {j+1} moving or noisy: {p[:,j].tolist()}')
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


def move(node,arm,stream,tr,p,q,row,servo,seen,folder):
    dur=row["duration_s"]
    bounds=np.column_stack((np.ceil(tr.a.low),np.floor(tr.a.high))).astype(int)
    expected=[(j+1,int(v)) for j,v in enumerate(q) if v!=p[j]]
    start=stream.last[1]
    sent=False
    def log(event,**kw):
        nonlocal sent
        if event=='dispatch_intent':
            sent=True
        if event=='stop_requested':
            print('STOP requested J1–J5 · physical stop unconfirmed')
    def check():
        interrupt()
        require(not (folder/'STOP').exists(),'STOP file')
        guard_controller(servo)
        check_paths(node,arm)
        for group in seen:
            require(len(group)<=int(sent) and all(
                unit=='pulse' and msg==expected and abs(seconds-dur)<1e-5
                for unit,msg,seconds in group),'external or mismatched command')
    def validate(x):
        require(tr.fk(x)[:3,3][2]>0,'base plane')
        delta=q-p[:5]
        u=np.clip(np.dot(x[:5]-p[:5],delta)/np.dot(delta,delta),0,1)
        require(max(abs(x[:5]-p[:5]-u*delta))<=POLICY.path_pulse,'outside joint path')
    def assess(x):
        check()
        require(all(len(g)==1 for g in seen),'missing echo or forwarding')
        return classify(q,x,p,pose_error(tr.fk(q),tr.fk(x)))
    end,_=execute_segment(arm,tr.a,row,bounds,p,start,
        lambda prev:stream.sample(prev,log),check,log,validate_actual=validate,
        assess=assess,rate=22)
    print('Settled',end,'target minus measured',q-end[:5])


def session(node,tr,arm,seen,folder):
    dur,step=3.,10
    print(HELP)
    print('Clear the whole path. STOP is a software request. Keep power disconnect accessible.')
    while True:
        cmd=' '.join(input('teach-manual> ').upper().split())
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
                dur=parse_duration(cmd)
                print('DUR',dur)
                continue
            if cmd.startswith('STEP '):
                step=parse_step(cmd)
                print('STEP',step)
                continue
            if cmd=='POSE LIST':
                print(sorted(x.stem for x in folder.glob('*.json')))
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
                require(sys.stdin.isatty(),'live terminal required')
                row=plan(tr,p,q,dur)
                try:
                    move(node,arm,stream,tr,p,q,row,servo,seen,folder)
                except Exception as exc:
                    print('HALT',exc,'· session closed, inspect before resuming')
                    return
            finally:
                stream.close()
        except (ValueError,RuntimeError,OverflowError,TimeoutError,OSError) as exc:
            print('REJECTED',exc)


def run():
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
        session(node,tr,arm,seen,FOLDER)
    except (KeyboardInterrupt,EOFError):
        print('Session closed')
    finally:
        node.destroy_node()
        rclpy.shutdown()
        lock.close()
