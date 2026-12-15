"""One reviewed free-space batch. Default is read-only. No automatic retry."""
import argparse
from hashlib import sha256
import json
import os
from pathlib import Path
import signal
import subprocess
import time

import numpy as np
from scipy.spatial.transform import Rotation
from deployment.local.phase1_adapter import ArmMap, NAMES, URDF, CONFIG
from deployment.local.phase1_replay import recover
from deployment.local.phase1_supervised import (CONFIG_FILE, DRIVER, TOPIC, active_graph,
    collect, digest, execute_segment, owner, require, sample)
from deployment.local.vendor_servo_snapshot import SERVICE
from workspace_analysis.robot.model import load_model
from workspace_analysis.retargeting.reference_ik import ReferencePoseIK
from workspace_analysis.retargeting.pipeline import retarget_offline

PROFILE = Path(__file__).with_name("phase1_envelope.json")
PROFILE_SHA = "73ff95f91b70c8eeec42e01fdfeb7aaa7ab4eb1f28fccf066d89efdb381bd929"


def profile():
    data=PROFILE.read_bytes()
    require(sha256(data).hexdigest()==PROFILE_SHA,"unreviewed envelope")
    return json.loads(data)


def pose_error(goal, actual):
    return [float(np.linalg.norm(goal[:3,3]-actual[:3,3])),
            float(Rotation.from_matrix(goal[:3,:3]@actual[:3,:3].T).magnitude())]


class Batch:
    def __init__(self, adapter, ik, env, origin, action):
        self.a,self.ik,self.env,self.action=adapter,ik,env,action
        self.bounds=np.array(env["bounds"])
        self.origin=origin.copy()
        require(max(abs(origin-np.array(env["initial_pulse"])))<=env["start_tolerance"],"batch initial state")
        self.center=self.pose(origin)
        self.validate(origin)

    def pose(self,p):
        return self.ik.tcp(self.a.decode([p[:5]])[0])

    def validate(self,p):
        require(np.all(p[:5]>=self.bounds[:,0]) and np.all(p[:5]<=self.bounds[:,1])
                and abs(p[5]-self.origin[5])<=3,"outside batch bounds")
        require(pose_error(self.center,self.pose(p))[0]<=self.env["radius_m"],"outside EE sphere")

    def segment(self,start,q,goal,stage):
        env=self.env
        target=self.a.encode([q],names=NAMES,units="absolute_rad",model_sha=URDF,local=self.bounds)[0]
        end=np.r_[target,start[5]]
        diff=abs(target-start[:5])
        require(5<=max(diff)<=env["max_step"] and sum(diff)<=env["max_total"],"unobservable or excessive step")
        duration=max(env["duration_s"][0],float(max(diff))/env["rate"])
        require(duration<=env["duration_s"][1],"duration")
        rounded=self.a.decode([target])[0]
        errors=[pose_error(goal,self.ik.tcp(x)) for x in (q,rounded)]
        require(all(x<=env["position_m"] and y<=env["orientation_rad"] for x,y in errors),"pose residual")
        for point in np.rint(np.linspace(start,end,1+int(max(diff)))).astype(int):
            self.validate(point)
        return dict(test=stage,start=start.tolist(),target_rad=list(q),pulse=target.tolist(),
                    duration_s=duration,urdf=URDF,goal=goal.tolist(),ik_error=errors[0],
                    rounded_error=errors[1],quantization_rad=(rounded-q).tolist(),
                    ee_offset_m=(self.pose(end)[:3,3]-self.center[:3,3]).tolist())

    def prepare(self,stage,start):
        self.validate(start)
        q0=self.a.decode([start[:5]])[0]
        origin=self.ik.tcp(q0)
        prev=start.copy()
        rows=[]
        if stage=="T3":
            r=retarget_offline(self.action,self.ik,q0,origin,np.eye(4),mode="source_faithful")
            for step in r["steps"][:self.env["t3_prefix"][1]]:
                try:
                    require(step["ik"]["accepted"],"original strict pose rejected")
                    row=self.segment(prev,step["ik"]["q_rad"],np.array(step["target_goal_T"]),stage)
                except ValueError as exc:
                    if len(rows)<self.env["t3_prefix"][0]:
                        raise
                    rows[-1]["next_rejection"]=str(exc)
                    break
                row.update(source="VLA_ORIGINAL_STRICT_PREFIX",index=step["index"],
                           sequence=self.env["t3_sequence"],action_sha=digest(self.action),
                           native=self.action["values"][step["index"]],source_goal=step["source_goal_T"])
                rows.append(row)
                prev[:5]=row["pulse"]
            require(len(rows)>=self.env["t3_prefix"][0],"no strict prefix")
            return rows
        require(stage in ("T2-A","T2-B"),"stage")
        q_prev=q0
        for delta in ([self.env["t2a"]] if stage=="T2-A" else self.env["t2b"]):
            witness=q0.copy()
            witness[0]+=delta*self.a.scale[0]
            goal=self.ik.tcp(witness)
            q=witness
            if stage=="T2-B":
                sol=self.ik.solve(goal,q_prev)
                require(sol.accepted,"T2-B IK rejected")
                q=np.array(sol.q_rad)
            row=self.segment(prev,q,goal,stage)
            row.update(witness_rad=witness.tolist(),index=len(rows))
            rows.append(row)
            prev[:5]=row["pulse"]
            q_prev=q
        return rows

def main():
    import rclpy
    from rclpy.signals import SignalHandlerOptions
    from ros_robot_controller import ros_robot_controller_node
    from ros_robot_controller_msgs.srv import GetBusServoState
    from servo_controller_msgs.msg import ServosPosition
    parser=argparse.ArgumentParser()
    parser.add_argument("--data",type=Path,required=True)
    parser.add_argument("--out",type=Path,required=True)
    parser.add_argument("--review",type=Path)
    args=parser.parse_args()
    env=profile()
    args.out.mkdir(exist_ok=False)
    def log(event,**kw):
        row=dict(event=event,wall_ns=time.time_ns(),mono_ns=time.monotonic_ns(),**kw)
        with (args.out/"events.jsonl").open("a") as f:
            print(json.dumps(row,allow_nan=False),file=f,flush=True)
        if event in ("dispatch_intent","reached","failure","stop_requested","accepted_segment"):
            print(row,flush=True)
    model=load_model("workspace_analysis/config/workspace.yaml")
    adapter=ArmMap(model,CONFIG_FILE,json.loads((args.data/"limits.json").read_text()))
    ik=ReferencePoseIK(model)
    require(sha256(Path(ros_robot_controller_node.__file__).read_bytes()).hexdigest()==DRIVER,"driver changed")
    records=recover(Path(os.environ["HIST_RUN"]),args.data/"baseline.json")
    action=next(x["action"] for x in records if x["sequence"]==env["t3_sequence"])
    identity=dict(owner=owner(),boot=Path("/proc/sys/kernel/random/boot_id").read_text().strip(),
                  git=subprocess.check_output(["git","rev-parse","HEAD"],text=True).strip(),
                  source={p.name:sha256(p.read_bytes()).hexdigest() for p in Path(__file__).parent.glob("phase1*.py")},
                  envelope=env,action_sha=digest(action),urdf=URDF,config=CONFIG)
    log("identity",**identity)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node=rclpy.create_node("phase1_batch")
    client=node.create_client(GetBusServoState,SERVICE)
    observed=[]
    expected=[]
    node.create_subscription(ServosPosition,TOPIC,lambda m:observed.append(
        (m.position_unit,[(int(x.id),float(x.position)) for x in m.position])),10)
    def check():
        require(not (args.data/"STOP").exists(),"STOP")
        require(observed==expected[:len(observed)],"other command on servo controller")
        require(arm.servo_position_pub.get_subscription_count()==2 and
                arm.bus_state_pub.get_subscription_count()==1,"position or stop path missing")
    def cancel(*_):
        raise KeyboardInterrupt("revoked")
    for sig in (signal.SIGINT,signal.SIGTERM,signal.SIGHUP):
        signal.signal(sig,cancel)
    stages=("T2-A","T2-B","T3")
    try:
        require(client.wait_for_service(timeout_sec=4),"no vendor readback")
        start,last=collect(node,client,log)
        active_graph(node)
        require(not observed,"other commands")
        if not args.review:
            batch=Batch(adapter,ik,env,start,action)
            simulated=start.copy()
            preview=[]
            for stage in stages:
                rows=batch.prepare(stage,simulated)
                print(stage,[(r["pulse"],r["duration_s"],np.round(np.array(r["ee_offset_m"])*1000,2).tolist()) for r in rows])
                preview.extend(rows)
                simulated[:5]=rows[-1]["pulse"]
            plan=dict(identity=identity,initial=start.tolist(),preview=preview,prepared_ns=time.monotonic_ns())
            (args.out/"plan.json").write_text(json.dumps(plan,indent=2,allow_nan=False))
            print("DRY_RUN",digest(plan),start,flush=True)
            return
        plan=json.loads(args.review.read_text())
        require(plan["identity"]==identity,"review identity mismatch")
        require(0<=time.monotonic_ns()-plan["prepared_ns"]<900e9,"expired batch")
        require(input("Type APPROVE plus batch SHA or STOP: ").strip()=="APPROVE "+digest(plan),"revoked")
        require(0<=time.monotonic_ns()-plan["prepared_ns"]<900e9,"expired batch")
        from cable_robot_control.arm_interface import ArmInterface
        from cable_robot_control.safety import ArmLimits
        # Position has the named controller and our echo monitor. STOP has only the RRC owner.
        arm=ArmInterface(node,ArmLimits([1,2,3,4,5],10),topic_timeout_sec=.12)
        log("approved",plan_sha=digest(plan),physical_stop="supervised power disconnect")
        last_end=np.array(plan["initial"])
        for stage in stages:
            require(owner()==identity["owner"],"RRC changed")
            start,last=collect(node,client,log)
            check()
            require(max(abs(start-last_end))<=env["start_tolerance"],"stage start drift")
            if stage=="T2-A":
                batch=Batch(adapter,ik,env,start,action)
            rows=batch.prepare(stage,start)
            log("stage",stage=stage,start=start.tolist(),rows=rows)
            for template in rows:
                actual,last=collect(node,client,log)
                check()
                require(max(abs(actual-last_end))<=env["start_tolerance"],"segment start drift")
                require(max(abs(actual[:5]-np.array(template["start"][:5])))<=4,"off planned path")
                row=batch.segment(actual,template["target_rad"],np.array(template["goal"]),stage)
                require(row["pulse"]==template["pulse"] and len(expected)<env["max_segments"],"command mismatch")
                if stage!="T3":
                    require(row["pulse"][1:]==start[1:5].tolist(),"non-base T2 motion")
                    row["start"][1:5]=row["pulse"][1:]
                expected.append(("pulse",[(i+1,float(v)) for i,v in enumerate(row["pulse"]) if v!=row["start"][i]]))
                log("validated",plan=row)
                end,ts=execute_segment(arm,adapter,row,batch.bounds,actual,last,
                    lambda prev:sample(node,client,prev,log),check,log,envelope=env,validate_actual=batch.validate)
                require(expected==observed,"missing or conflicting command echo")
                err=pose_error(np.array(row["goal"]),batch.pose(end))
                log("accepted_segment",stage=stage,index=template["index"],measured_error_m_rad=err,
                    target_minus_actual=(np.array(row["pulse"])-end[:5]).tolist(),actual=end.tolist())
                require(err[0]<=env["position_m"] and err[1]<=env["orientation_rad"],"measured nominal FK error")
                last_end=end
        log("complete",segments=len(expected))
        print("BATCH_COMPLETE",len(expected),flush=True)
    except BaseException as exc:
        log("failure",detail=repr(exc))
        raise
    finally:
        time.sleep(.2)
        node.destroy_node()
        rclpy.shutdown()


if __name__=="__main__":
    main()
