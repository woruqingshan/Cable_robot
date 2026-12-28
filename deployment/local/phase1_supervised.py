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
from deployment.local.phase16g4_supervision import POLICY, raw_decision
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


STOCK = Path("/home/ubuntu/ros2_ws/install/ros_robot_controller")
ENHANCED = Path("/home/ubuntu/zsy_projects/runtime/vendor_feedback_candidate_task02_readonly/install/ros_robot_controller")
ENHANCED_HASHES = {
    "ros_robot_controller_node.py": "9cc19d0e640fabdcc92b63a559a01f119d949b2a687f2eafeacc0c0cc088412a",
    "ros_robot_controller_sdk.py": "38bf1cc16f504a5e26d0ec0207acf11781c238a82a0f27987f30f6b30aab1810",
    "vendor_feedback.py": "e1daef9a9ea7cdd49a2847822ddc82936127c5bd0e8c50cb9870e34b538fa175",
}


def driver_profile(unit, entry, env, *, readonly=False):
    if unit == "start_app_node.service":
        require(not readonly, "enhanced observation only")
        root = STOCK
        hashes = {"ros_robot_controller_node.py": DRIVER,
                  "ros_robot_controller_sdk.py": "c4dd48f3176a5dce1e8331846691ce995c0b3c2f79341cfc6c9e89dce1418a89"}
    else:
        prefix = "idc-rrc-readonly-" if readonly else "idc-vendor-feedback-full-"
        require(unit.startswith(prefix) and unit.endswith(".service"),
                "unexpected RRC service")
        root, hashes = ENHANCED, ENHANCED_HASHES
        require(env.get("IDC_VENDOR_FEEDBACK_ENABLED") == "1" and
                env.get("IDC_VENDOR_FEEDBACK_READ_ONLY_TRIAL", "0") == ("1" if readonly else "0") and
                float(env.get("IDC_VENDOR_FEEDBACK_HZ", 0)) == 10 and
                float(env.get("IDC_VENDOR_FEEDBACK_TIMEOUT_S", 0)) == .1,
                "unexpected feedback mode")
    require(Path(entry) == root/"lib/ros_robot_controller/ros_robot_controller", "unexpected RRC entry")
    return root, hashes


def owner(*, readonly=False):
    from ros_robot_controller import ros_robot_controller_node
    pid, = subprocess.check_output(["sudo","-n","fuser","/dev/rrc"],timeout=2,
                                   stderr=subprocess.DEVNULL,text=True).split()
    proc = Path("/proc") / str(int(pid))
    unit, = {line.split("/")[-1] for line in (proc/"cgroup").read_text().splitlines()
             if line.endswith(".service")}
    entry = (proc/"cmdline").read_bytes().split(b"\0")[1].decode()
    env = dict(item.split("=",1) for item in (proc/"environ").read_text().split("\0")
               if item.startswith(("IDC_VENDOR_", "PYTHONPATH=")))
    root, hashes = driver_profile(unit, entry, env, readonly=readonly)
    folders = [Path(d)/"ros_robot_controller" for d in env["PYTHONPATH"].split(":") if d]
    package = next((d for d in folders if (d/"ros_robot_controller_node.py").is_file()), None)
    require(package is not None and package.resolve() == Path(ros_robot_controller_node.__file__).resolve().parent,
            "driver overlay mismatch")
    if root == ENHANCED:
        require(root in package.resolve().parents, "unexpected enhanced overlay")
    require(all(sha256((package/name).read_bytes()).hexdigest()==value for name,value in hashes.items()),
            "driver identity mismatch")
    return [pid, (proc/"stat").read_text().split()[21], os.path.realpath("/dev/rrc"), unit, hashes]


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
    return len(samples)>=3 and bool(np.all(np.ptp(samples[-3:],axis=0)<=POLICY.stable_range))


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


def active_graph(node, *, observe_bus=False):
    for topic,name in [(TOPIC,"controller_manager"),(BUS+"set_state","ros_robot_controller"),
                       (BUS+"set_position","ros_robot_controller")]:
        subs=node.get_subscriptions_info_by_topic(topic)
        names=sorted((s.node_namespace,s.node_name) for s in subs)
        expected=[("/",name)]
        if topic==TOPIC or (observe_bus and topic==BUS+'set_position'):
            expected.append((node.get_namespace(),node.get_name()))
        require(names==sorted(expected),f"unexpected subscription: {topic} {names}")
    require([x.node_name for x in node.get_publishers_info_by_topic(BUS+"set_position")]==["servo_manager"],
            "unexpected bus publisher")


def reverse_diagnosis(start, delta, before, trigger, following):
    """Describe raw evidence after STOP, never authorize continuation."""
    direction = np.sign(delta)
    ix = np.where((trigger[:5]-start[:5])*direction < -3)[0]
    if not len(ix) or before is None or len(following) != 3:
        return "UNCONFIRMED"
    offset = (trigger[ix]-start[ix])*direction[ix]
    later = (np.asarray(following)[:, ix]-start[ix])*direction[ix]
    if np.any(later[0] < -3):
        return "CONSECUTIVE_REVERSE_READINGS"
    if (len(ix)==1 and min(offset)>=-5 and
            np.all(abs(before[ix]-start[ix])<=2) and
            np.all(abs(later)<=2)):
        return "ISOLATED_READING_AFTER_STOP"
    return "UNCONFIRMED"


def diagnose_after_stop(start, delta, before, trigger, sent, previous, read, log):
    # No validated physical stopping bound: STOP always precedes this probe.
    frames, stamps = [], []
    deadline = time.monotonic()+.65
    error = None
    for _ in range(3):
        try:
            if time.monotonic() >= deadline:
                break
            p, stamp = read(previous)
            if not 0 < stamp-previous <= 500_000_000 or time.monotonic() > deadline:
                break
            frames.append(p)
            stamps.append(stamp)
            previous = stamp
        except Exception as exc:
            error = repr(exc)
            break
    log("reverse_evidence", verdict=reverse_diagnosis(start,delta,before,trigger,frames),
        sent_ns=sent, prior=None if before is None else before.tolist(),
        trigger=trigger.tolist(), subsequent=[v.tolist() for v in frames],
        response_ns=stamps, error=error)

def execute_segment(arm, adapter, plan_data, bounds, start, previous, read, check, log, *, validate_actual=None, assess=None, rate=None, window_reference=False):
    target=adapter.encode([plan_data["target_rad"]],names=NAMES,units="absolute_rad",
        model_sha=plan_data["urdf"],local=bounds)[0]
    require(target.tolist()==plan_data["pulse"],"target mismatch")
    expected=np.array(plan_data["start"])
    require(np.max(abs(start-expected))<=2,"start changed; repeat dry-run")
    delta=target-start[:5]
    duration=plan_data["duration_s"]
    require(np.isfinite(duration) and .02<=duration<=30,"vendor duration")
    if assess is not None:
        require(validate_actual is not None and rate and np.isfinite(rate)
                and max(abs(delta))<=duration*rate+1e-8,"invalid runtime timing or workspace")
        validate_actual(start)
    changed={i+1:int(v) for i,v in enumerate(target) if v!=expected[i]}
    require(all(1<=i<=5 for i in changed),"arm only")
    if not changed:
        require(assess is not None,"unchanged historical target")
        check()
        require(0<=time.monotonic_ns()-previous<=POLICY.fresh_ns,"stale start")
        verdict=assess(start)
        require(verdict["state"]!="FAILED","invalid stationary target")
        log("stationary",actual=start.tolist(),**verdict)
        return start,previous
    check()
    require(0<=time.monotonic_ns()-previous<=POLICY.fresh_ns,"stale start")
    log("dispatch_intent",command=changed,duration=duration,measured_start=start.tolist())
    reverse = prior = decision = None
    try:
        before=time.monotonic_ns()
        arm.move_joint(changed,duration)
        sent=time.monotonic_ns()
        log("published",sent_ns=sent,before_ns=before)
        settled=[]
        while time.monotonic_ns()-sent < (duration+POLICY.settling_s)*1e9:
            check()
            p,end=read(max(previous,sent))
            require(0<end-previous<=POLICY.gap_ns,"feedback gap")
            previous=end
            measured=adapter.decode([p[:5]])[0]
            log("tracking",pulse=p.tolist(),rad=measured.tolist(),target_minus_actual=(target-p[:5]).tolist(),
                error_rad=(np.array(plan_data["target_rad"])-measured).tolist(),received_ns=end)
            decision=raw_decision(start,target,p,bounds,prior)
            if decision["stop"]:
                if decision["kind"]=="ACTIVE_REVERSE":
                    reverse=p.copy()
                raise ValueError(decision["reason"])
            if validate_actual is not None:
                validate_actual(p)
            if decision["kind"]!="NORMAL":
                log("feedback_watch",decision=decision)
            prior=p.copy()
            check()
            require(end-sent < (duration+POLICY.settling_s)*1e9,"timeout")
            if end-sent >= duration*1e9:
                settled.append(p)
                if assess is not None:
                    if len(settled)>=POLICY.settled_samples and stable(settled):
                        if window_reference:
                            reference = np.rint(np.median(settled[-POLICY.settled_samples:],axis=0)).astype(int)
                            log("settling_reference",last=p.tolist(),reference=reference.tolist())
                            validate_actual(reference)
                            # The final raw sample must also pass the original check.
                            require(assess(p)["state"]!="FAILED","tracking deviation or no response")
                            p=reference
                        verdict=assess(p)
                        log("settled",actual=p.tolist(),**verdict)
                        require(verdict["state"]!="FAILED","tracking deviation or no response")
                        return p,end
                elif arrived(settled,target,start):
                    log("reached",actual=p.tolist(),settled_samples=len(settled))
                    return p,end
            time.sleep(.08)
        raise TimeoutError("no stable arrival")
    except BaseException:
        arm.stop_arm()
        log("stop_requested")
        if decision and decision["stop"]:
            log("raw_decision",decision=decision)
        if reverse is not None and getattr(read, "enhanced_audit", False):
            diagnose_after_stop(start,delta,prior,reverse,sent,previous,read,log)
        raise


def main():
    import rclpy
    from rclpy.signals import SignalHandlerOptions
    from ros_robot_controller_msgs.srv import GetBusServoState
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
