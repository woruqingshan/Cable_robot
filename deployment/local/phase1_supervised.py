"""Supervised Phase 1, one explicitly reviewed arm-only segment per invocation.

Run as a module with the vendor ROS underlay. Dry-run does not construct publishers.
The STOP file or terminal interrupt cancels execution; physical stop is independent.
"""
from dataclasses import asdict
import argparse
import json
import os
from pathlib import Path
import subprocess
import time
import signal
from hashlib import sha256
import numpy as np
from scipy.spatial.transform import Rotation
from deployment.local.phase1_adapter import ArmMap, URDF, CONFIG, NAMES
from deployment.local.vendor_servo_snapshot import SERVICE, query_once
from workspace_analysis.robot.model import load_model
from workspace_analysis.retargeting.reference_ik import ReferencePoseIK
from workspace_analysis.retargeting.pipeline import retarget_offline

DRIVER = "4d37d84c6eff0629f5f73ddca2b140cc0af555175fe3f68f8a3359123a716627"
TOPIC = "/servo_controller"
BUS = "/ros_robot_controller/bus_servo/"
CONFIG_FILE = Path.home() / "ros2_ws/install/servo_controller/share/servo_controller/config/servo_controller.yaml"


def require(ok, message):
    if not ok:
        raise ValueError(message)


def digest(obj):
    return sha256(json.dumps(obj,sort_keys=True,allow_nan=False).encode()).hexdigest()


def owner():
    pid, = subprocess.check_output(["sudo","-n","fuser","/dev/rrc"],timeout=2,
                                   stderr=subprocess.DEVNULL,text=True).split()
    proc = Path("/proc") / str(int(pid))
    require("start_app_node.service" in (proc/"cgroup").read_text()
            and b"/ros_robot_controller/lib/ros_robot_controller/ros_robot_controller\x00"
            in (proc/"cmdline").read_bytes(), "unexpected RRC owner")
    return [pid, (proc/"stat").read_text().split()[21], os.path.realpath("/dev/rrc")]


def position(sample, now, previous=0):
    start=sample["host_request_start_monotonic_ns"]
    end=sample["host_response_end_monotonic_ns"]
    require(sample["valid"] is True and sample["source_type"]=="vendor_sdk_get_state_service"
            and sample["service"]==SERVICE and previous < start <= end <= now
            and now-start <= 500_000_000, "stale/reused/future or invalid feedback")
    raw=[sample["pulses"][str(i)] for i in (1,2,3,4,5,10)]
    require(all(type(p) is int and 0<=p<=1000 for p in raw),"invalid pulse")
    return np.array(raw)


def plan(adapter, ik, start, label, *, delta=None, action=None):
    q0=adapter.decode([start[:5]])[0]
    origin=ik.tcp(q0)
    evidence={}
    if label in ("T2-A","T2-B"):
        require(action is None and type(delta) is int and 5<=abs(delta)<=12,"bad witness step")
        witness=q0.copy()
        witness[0]+=delta*adapter.scale[0]
        goal=ik.tcp(witness)
        evidence["known_q"]=witness.tolist()
        q=witness
        if label=="T2-B":
            sol=ik.solve(goal,q0)
            require(sol.accepted,"witness IK rejected")
            q=sol.q_rad
            evidence["ik"]=asdict(sol)
    elif label=="T3":
        require(delta is None and action is not None,"original action required")
        result=retarget_offline(action,ik,q0,origin,np.eye(4),mode="source_faithful")
        step=result["steps"][0]
        require(step["ik"]["accepted"],"original first step failed")
        goal=np.asarray(step["target_goal_T"])
        q=step["ik"]["q_rad"]
        evidence=dict(action_sha=digest(action),native_action=action["values"],action_id=result["action_id"],
                      step=0,source="VLA_ORIGINAL_STRICT_PREFIX",ik=step["ik"],
                      completed_offline=result["completed_steps"],assumptions="source_T0=FK(q0); base,T_ee_tcp=I")
    else:
        raise ValueError("unknown test")
    p=adapter.encode([q],names=NAMES,units="absolute_rad",model_sha=URDF)[0]
    diff=p-start[:5]
    require(5<=max(abs(diff))<=12 and sum(abs(diff))<=24,"not a small observable segment")
    require(p[2]>=start[2] and p[2]>=10,"joint3 approach to upper limit")
    actual_q=adapter.decode([p])[0]
    final=ik.tcp(actual_q)
    err=float(np.linalg.norm(goal[:3,3]-final[:3,3]))
    rot=float(Rotation.from_matrix(goal[:3,:3]@final[:3,:3].T).magnitude())
    require(err<=.005 and rot<=.10,"rounded pose rejected")
    path=np.rint(np.linspace(start[:5],p,1+max(abs(diff)))).astype(int)
    poses=[ik.tcp(x) for x in adapter.decode(path)]
    reach=max(float(np.linalg.norm(x[:3,3]-origin[:3,3])) for x in poses)
    require(reach<=.010,"nominal EE excursion above 10 mm")
    return dict(test=label, start=start.tolist(), target_rad=list(q), pulse=p.tolist(),
                delta=diff.tolist(), duration_s=max(2.,float(max(abs(diff)))/5),
                path=path.tolist(),nominal_peak_m=reach,nominal_delta_m=(final[:3,3]-origin[:3,3]).tolist(),
                urdf=URDF,config=CONFIG,goal=goal.tolist(),rounded_error_m_rad=[err,rot],
                evidence=evidence,collision="UNVERIFIED",calibrated=False)

def stable(samples):
    return len(samples)>=3 and bool(np.all(np.ptp(samples[-3:],axis=0)<=2))


def arrived(samples, target, initial):
    if not stable(samples):
        return False
    error=np.array(samples[-3:])[:,:5]-target
    dominant=int(np.argmax(abs(target-initial[:5])))
    movement=np.array(samples[-3:])[:,dominant]-initial[dominant]
    return bool(np.max(abs(error))<=4 and np.min(movement*np.sign(target[dominant]-initial[dominant]))>=3)


def sample(node,client,prev,log):
    snap=query_once(node,client,deadline_s=.45)
    log("read",sample=snap)
    return position(snap,time.monotonic_ns(),prev),snap["host_response_end_monotonic_ns"]


def collect(node,client,log):
    time.sleep(.6)
    rows=[]
    last=0
    for _ in range(5):
        p,last=sample(node,client,last,log)
        rows.append(p)
        time.sleep(.06)
    require(stable(rows),"unstable start")
    return rows[-1],last


def active_graph(node):
    for topic,name in [(TOPIC,"controller_manager"),(BUS+"set_state","ros_robot_controller"),
                       (BUS+"set_position","ros_robot_controller")]:
        subs=node.get_subscriptions_info_by_topic(topic)
        names=sorted((s.node_namespace,s.node_name) for s in subs)
        expected=[("/",name)]
        if topic==TOPIC:
            expected.append((node.get_namespace(),node.get_name()))
        require(names==sorted(expected),f"unexpected subscription: {topic} {names}")
    require([x.node_name for x in node.get_publishers_info_by_topic(BUS+"set_position")]==["servo_manager"],
            "unexpected bus publisher")


def execute_segment(arm, adapter, plan_data, bounds, start, previous, read, check, log, *, envelope=None, validate_actual=None):
    target=adapter.encode([plan_data["target_rad"]],names=NAMES,units="absolute_rad",
        model_sha=plan_data["urdf"],local=bounds)[0]
    require(target.tolist()==plan_data["pulse"],"target mismatch")
    expected=np.array(plan_data["start"])
    require(np.max(abs(start-expected))<=2,"start changed; repeat dry-run")
    delta=target-start[:5]
    if envelope is None:
        require(np.max(abs(delta))<=12 and sum(abs(delta))<=24,"step bound")
    else:
        require(max(abs(delta))<=envelope["max_step"] and sum(abs(delta))<=envelope["max_total"],"step bound")
        require(validate_actual is not None,"feedback guard missing")
        validate_actual(start)
        lo,hi=envelope["duration_s"]
        require(lo<=plan_data["duration_s"]<=hi and
                max(abs(delta))<=plan_data["duration_s"]*envelope["rate"]+1e-8,"batch speed")

    changed={i+1:int(v) for i,v in enumerate(target) if v!=expected[i]}
    require(changed and all(1<=i<=5 for i in changed),"arm only")
    duration=plan_data["duration_s"]
    check()
    require(0<=time.monotonic_ns()-previous<=300_000_000,"stale start")
    log("dispatch_intent",command=changed,duration=duration,measured_start=start.tolist())
    try:
        arm.move_joint(changed,duration)
        sent=time.monotonic_ns()
        log("published",sent_ns=sent)
        settled=[]
        while time.monotonic_ns()-sent < (duration+2)*1e9:
            check()
            p,end=read(max(previous,sent))
            require(0<end-previous<=500_000_000,"feedback gap")
            previous=end
            measured=adapter.decode([p[:5]])[0]
            log("tracking",pulse=p.tolist(),rad=measured.tolist(),target_minus_actual=(target-p[:5]).tolist(),
                error_rad=(np.array(plan_data["target_rad"])-measured).tolist(),received_ns=end)
            require(np.all(p[:5]>=bounds[:,0]) and np.all(p[:5]<=bounds[:,1]) and abs(p[5]-start[5])<=3,
                    "local range or gripper drift")
            if validate_actual is not None:
                validate_actual(p)
                require(np.all((p[:5]-start[:5])*np.sign(delta)>=-3),"reverse motion")
                require(np.all(p[:5]>=np.minimum(start[:5],target)-5) and
                        np.all(p[:5]<=np.maximum(start[:5],target)+5),"unexpected excursion")
            check()
            require(end-sent < (duration+2)*1e9,"timeout")
            if end-sent >= duration*1e9:
                settled.append(p)
                if arrived(settled,target,start):
                    log("reached",actual=p.tolist(),settled_samples=len(settled))
                    return p,end
            time.sleep(.08)
        raise TimeoutError("no stable arrival")
    except BaseException:
        arm.stop_arm()
        log("stop_requested")
        raise


def main():
    import rclpy
    from rclpy.signals import SignalHandlerOptions
    from ros_robot_controller_msgs.srv import GetBusServoState
    from ros_robot_controller import ros_robot_controller_node
    from servo_controller_msgs.msg import ServosPosition
    parser=argparse.ArgumentParser()
    parser.add_argument("--test",required=True,choices=["T2-A","T2-B","T3"])
    parser.add_argument("--delta",type=int)
    parser.add_argument("--data",type=Path,required=True)
    parser.add_argument("--out",type=Path,required=True)
    parser.add_argument("--review",type=Path)
    parser.add_argument("--sequence",type=int)
    args=parser.parse_args()
    args.out.mkdir(exist_ok=False)
    def log(event,**values):
        with (args.out/"events.jsonl").open("a") as f:
            print(json.dumps(dict(event=event,wall_ns=time.time_ns(),mono_ns=time.monotonic_ns(),**values),
                             allow_nan=False),file=f,flush=True)
    model=load_model("workspace_analysis/config/workspace.yaml")
    adapter=ArmMap(model,CONFIG_FILE,json.loads((args.data/"limits.json").read_text()))
    ik=ReferencePoseIK(model)
    require(sha256(Path(ros_robot_controller_node.__file__).read_bytes()).hexdigest()==DRIVER,"driver identity")
    action=None
    if args.test=="T3":
        from deployment.local.phase1_replay import recover
        items=recover(Path(os.environ["HIST_RUN"]), args.data/"baseline.json")
        action=next(row["action"] for row in items if row["sequence"]==args.sequence)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node=rclpy.create_node("phase1_supervised")
    client=node.create_client(GetBusServoState,SERVICE)
    active=[]
    node.create_subscription(ServosPosition,TOPIC,lambda msg: active.append(
        (msg.position_unit,[(int(v.id),float(v.position)) for v in msg.position])),10)
    try:
        identity=owner()
        require(client.wait_for_service(timeout_sec=4),"no feedback service")
        log("owner",identity=identity)
        start,last=collect(node,client,log)
        active_graph(node)
        require(not active,"other commands detected")
        if not args.review:
            result=plan(adapter,ik,start,args.test,delta=args.delta,action=action)
            target=np.array(result["pulse"])
            bounds=np.column_stack((np.minimum(start[:5],target)-5,np.maximum(start[:5],target)+5))
            require(bounds[2,0]>=5,"joint3 lower pulse buffer")
            result.update(owner=identity,local=bounds.tolist(),boot=Path("/proc/sys/kernel/random/boot_id").read_text().strip(),
                          prepared_ns=time.monotonic_ns(),sequence=args.sequence,witness_delta=args.delta)
            (args.out/"plan.json").write_text(json.dumps(result,indent=2,allow_nan=False))
            print("DRY_RUN",digest(result),{k:v for k,v in result.items() if k not in ("path","evidence","goal")},flush=True)
            return
        from cable_robot_control.arm_interface import ArmInterface
        from cable_robot_control.safety import ArmLimits
        r=json.loads(args.review.read_text())
        require(r["owner"]==identity and r["boot"]==Path("/proc/sys/kernel/random/boot_id").read_text().strip(),
                "driver or boot changed")
        regenerated=plan(adapter,ik,np.array(r["start"]),args.test,delta=args.delta,action=action)
        for key,value in regenerated.items():
            if key!="evidence":
                require(value==r[key],"reviewed plan changed: "+key)
        if action:
            require(digest(action)==r["evidence"]["action_sha"],"action mismatch")
        bounds=np.array(r["local"])
        goal=np.array(r["pulse"])
        ordered=np.array(r["start"][:5])
        require(np.array_equal(bounds,np.column_stack((np.minimum(ordered,goal)-5,np.maximum(ordered,goal)+5)))
                and bounds[2,0]>=5,"changed envelope")
        require(0<=time.monotonic_ns()-r["prepared_ns"]<900e9,"plan expired")
        review_hash=digest(r)
        print("REVIEW",review_hash,r["test"],r["start"],r["pulse"],r["duration_s"],flush=True)
        require(input("Type APPROVE plus full SHA or STOP: ").strip()=="APPROVE "+review_hash,"revoked")
        log("confirmed",review_hash=review_hash,plan=r)
        # Position has the named controller and our echo monitor. STOP has only the RRC owner.
        arm=ArmInterface(node,ArmLimits([1,2,3,4,5],10),topic_timeout_sec=.12)
        def cancel(*_):
            raise KeyboardInterrupt("revoked")
        for sig in (signal.SIGINT,signal.SIGTERM,signal.SIGHUP):
            signal.signal(sig,cancel)
        expected=[(i+1,float(v)) for i,v in enumerate(goal) if v!=ordered[i]]
        def check():
            require(not (args.data/"STOP").exists(),"STOP")
            require(not active or active==[("pulse",expected)],"unexpected concurrent command")
            require(arm.servo_position_pub.get_subscription_count()==2 and
                    arm.bus_state_pub.get_subscription_count()==1,"control or stop unavailable")
        start,last=collect(node,client,log)
        active_graph(node)
        require(not active and owner()==identity,"other traffic or changed owner")
        require(0<=time.monotonic_ns()-r["prepared_ns"]<900e9,"plan expired")
        execute_segment(arm,adapter,r,bounds,start,last,lambda prev:sample(node,client,prev,log),check,log)
        print("REACHED",flush=True)
    except BaseException as exc:
        log("failure",detail=repr(exc))
        raise
    finally:
        time.sleep(.18)
        node.destroy_node()
        rclpy.shutdown()


if __name__=="__main__":
    main()
