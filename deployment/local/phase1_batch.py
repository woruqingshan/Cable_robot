"""Review a runtime trajectory once. Phase 1.4 re-plans each stroke from feedback."""
import argparse
from hashlib import sha256
import json
import os
from pathlib import Path
import signal
import subprocess
import time

import numpy as np
from deployment.local.phase16g4_supervision import POLICY, outcomes
from deployment.local.phase1_adapter import ArmMap, URDF, CONFIG
from deployment.local.phase1_replay import recover
from deployment.local.phase14_static import verify_window
from deployment.local.phase15_feedback import Stream, verify_enhanced
from deployment.local.phase14_taskspace import preview14, replan, assess14
from deployment.local.phase12_tracking import sample40, plan12, measured_row
from deployment.local.phase1_supervised import (CONFIG_FILE, TOPIC, BUS, active_graph,
    collect, digest, execute_segment, owner, require, sample)
from deployment.local.phase1_trajectory import Trajectory, pose_error, classify, review_path
from deployment.local.vendor_servo_snapshot import SERVICE
from workspace_analysis.robot.model import load_model
from workspace_analysis.retargeting.reference_ik import ReferencePoseIK
from workspace_analysis.retargeting.source_action import interpret_chunk


def stationary_evidence(req,data):
    """Legacy protocols keep the historical windows. I7 uses live Stream checks."""
    if req.get('kind') in ('i7_relative','i7_fixed'):
        from deployment.local.phase16i7 import checked_request
        checked_request(req)
        return None
    return max(data.glob("health*.json"),key=lambda p:p.stat().st_mtime_ns)


def preview(tr,start,req,actions):
    if req.get('kind') in ('i7_relative','i7_fixed'):
        from deployment.local.phase16i7 import checked_request
        req=checked_request(req)
    if req.get("kind")=="tag_cartesian":
        from deployment.local.phase16i6 import preview as cart_preview
        return cart_preview(tr,start,req)
    if req.get("kind")=="transfer":
        from deployment.local.phase16i_transfer import preview as staging
        return staging(tr,start,req)
    if req.get("kind") in ("jointspace","tag_joint"):
        from deployment.local.phase16g3_joint import preview as joint_preview
        return joint_preview(tr,start,req)
    if "suite" in req:
        from deployment.local.phase15_suite import preview_suite
        return preview_suite(tr,start,req)
    if req.get("kind")=="taskspace":
        return preview14(tr,start,req)
    if 'kind' in req:
        return plan12(tr,start,req,actions)
    paths={}
    simulated=start.copy()
    if req.get("offsets"):
        points=[start[:5]+[v,0,0,0,0] for v in req["offsets"]]
        t2=tr.preview(start,witness=tr.a.decode(points))
        require(not t2["first_failure"],"T2 rejected")
        paths["T2"]=t2["steps"]
        simulated[:5]=paths["T2"][-1]["pulse"]
    # Compare all six at the measured start. The combined preview separately
    # accounts for the predicted endpoint of T2, never used as live readback.
    candidates={}
    for seq,action in actions.items():
        trial=tr.preview(start,action=action)
        count=0
        for r in trial["steps"]:
            try:
                review_path(tr,np.array(r["start"]),r["pulse"],req["region"])
            except ValueError as e:
                trial["region_rejection"]=str(e)
                break
            count+=1
        trial["region_prefix"]=count
        candidates[str(seq)]=trial
    if req.get("sequence") is not None:
        trial=tr.preview(simulated,action=actions[req["sequence"]])
        length=req.get("prefix",len(trial["steps"]))
        require(type(length) is int and 0<length<=len(trial["steps"]),"unavailable strict prefix")
        paths["T3"]=trial["steps"][:length]
    require(paths,"empty plan")
    for path in paths.values():
        for r in path:
            review_path(tr,np.array(r["start"]),r["pulse"],req["region"])
    return paths,candidates


def main(batch=None):
    import rclpy
    from rclpy.signals import SignalHandlerOptions
    from ros_robot_controller_msgs.srv import GetBusServoState
    from servo_controller_msgs.msg import ServosPosition,ServoStateList
    from ros_robot_controller_msgs.msg import ServosPosition as BusPosition
    parser=argparse.ArgumentParser()
    parser.add_argument("--data",type=Path,required=True)
    parser.add_argument("--out",type=Path,required=True)
    group=parser.add_mutually_exclusive_group(required=True)
    group.add_argument("--request",type=Path)
    group.add_argument("--review",type=Path)
    args=parser.parse_args() if batch is None else batch.args
    args.out.mkdir(exist_ok=False)
    def log(event,**kw):
        row=dict(event=event,wall_ns=time.time_ns(),mono_ns=time.monotonic_ns(),**kw)
        with (args.out/"events.jsonl").open("a") as f:
            print(json.dumps(row,allow_nan=False),file=f,flush=True)
        if event in ("dispatch_intent","failure","stop_requested","settled","stationary","complete"):
            print(event,kw,flush=True)
    model=load_model("workspace_analysis/config/workspace.yaml") if batch is None else batch.tr.ik.model
    adapter=ArmMap(model,CONFIG_FILE,json.loads((args.data/"limits.json").read_text()))
    ik=ReferencePoseIK(model) if batch is None else batch.tr.ik
    plan=json.loads(args.review.read_text()) if args.review else None
    req=plan["request"] if plan else json.loads(args.request.read_text())
    if "kind" in req:
        actions={40:sample40(os.environ["HIST_RUN"])} if req["kind"]=="global" else {}
    else:
        actions={r["sequence"]:r["action"] for r in recover(Path(os.environ["HIST_RUN"]),args.data/"baseline.json")}
    identity=dict(owner=owner(),boot=Path("/proc/sys/kernel/random/boot_id").read_text().strip(),
                  git=subprocess.check_output(["git","rev-parse","HEAD"],text=True).strip(),
                  source={p.name:sha256(p.read_bytes()).hexdigest() for p in Path(__file__).parent.glob("phase1*.py")},
                  actions=digest(actions),urdf=URDF,config=CONFIG,limits=sha256((args.data/"limits.json").read_bytes()).hexdigest())
    i7 = req.get("kind") in ("i7_relative","i7_fixed")
    if batch is not None:
        require(i7 and req==batch.request and not args.review,"batch request changed")
    cartesian = i7 or req.get("kind")=="tag_cartesian"
    tagged = cartesian or req.get("kind")=="tag_joint"
    transfer = req.get("kind")=="transfer"
    single = tagged or transfer or req.get("kind")=="jointspace"
    taskspace = single or req.get("kind")=="taskspace"
    enhanced = taskspace and identity["owner"][3].startswith("idc-vendor-feedback-full-")
    suite = "suite" in req
    chain = suite and req.get("continuous") is True
    if single:
        from deployment.local.phase16g3_joint import specs as single_specs, relative
        if cartesian:
            from deployment.local.phase16i6 import specs as single_specs, endpoint as relative
        if transfer:
            from deployment.local.phase16i_transfer import specs as single_specs, waypoint as relative
        require(chain and enhanced and "reference" not in req, "joint mode requires enhanced chain")
    if suite:
        from deployment.local.phase15_suite import (controller, guard_controller, catalog, recovery,
            paired, check_review, monitored_plan, validate_tube, verify_runtime)
        keys = {"suite","region","kind","rate"}
        if chain:
            from deployment.local.phase15_suite import pilot_cases, visual_cases, continuous_cases, chain_review, chain_boundary
            from deployment.local.phase14_taskspace import plan_case
            keys.add("continuous")
            if "reference" in req:
                keys.add("reference")
        if single:
            keys.add("strokes")
        require(enhanced and set(req)==keys, "enhanced suite only")
        identity["controller"] = controller()
        specs = continuous_cases() if chain else catalog()
        if single:
            if i7:
                from deployment.local.phase16i7 import checked_request
                specs=single_specs(checked_request(req))
            else:
                specs = single_specs(req)
        elif chain and req["suite"] == ["G_pilot"]:
            specs = pilot_cases()
        elif chain and req["suite"] and req["suite"][0] in visual_cases():
            specs = visual_cases()
    if chain and (single or req["suite"] == ["G_pilot"] or
                  (req["suite"] and req["suite"][0] in visual_cases())):
        # cv2 and HTTP cold imports can take longer than a status TTL.
        from deployment.local.phase16_vision import visual_checkpoint, ready_optics
        if transfer:
            from deployment.local.phase16i_transfer import recording as visual_checkpoint
            ready_optics = visual_checkpoint
        if tagged:
            from deployment.local.phase16i_gate import checkpoint as visual_checkpoint
            from functools import partial
            ready_optics = partial(ready_optics,read=visual_checkpoint)
        if batch is None and (single or req["suite"] == ["G_pilot"]):
            log("optical_preflight", **ready_optics())
    verify = verify_window
    if enhanced:
        edge = adapter.limits/adapter.scale[:,None]+adapter.init[:,None]
        bounds = np.column_stack((np.maximum(adapter.low, np.ceil(edge.min(axis=1))),
                                  np.minimum(adapter.high, np.floor(edge.max(axis=1))))).astype(int)
        def verify(health, owner_id, now):
            return verify_enhanced(health, owner_id, now, bounds)
    if taskspace:
        health_file = stationary_evidence(req,args.data)
        if health_file is not None:
            health = json.loads(health_file.read_text())
            if args.review or suite:
                verify(health,identity["owner"],time.monotonic_ns())
            identity["health"] = digest(health)
        else:
            identity["protocol"]=req["kind"]
        from servo_controller import servo_controller, controller_manager
        from cable_robot_control import arm_interface
        from workspace_analysis.retargeting import reference_ik
        from deployment.local import vendor_servo_snapshot
        for module in (servo_controller,controller_manager,arm_interface,reference_ik,vendor_servo_snapshot):
            path = Path(module.__file__)
            identity["source"][path.name] = sha256(path.read_bytes()).hexdigest()
    log("identity",**identity)
    tr=Trajectory(adapter,ik,req["rate"])
    region=req["region"]
    if batch is None:
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node=rclpy.create_node("phase1_batch")
    client=node.create_client(GetBusServoState,SERVICE)
    observed,forwarded,expected=[],[],[]
    expected_times=[]
    cache={}
    def capture(kind,queue):
        def cb(m):
            msg=[(int(x.id),float(x.position)) for x in m.position]
            queue.append((getattr(m,"position_unit","pulse"),msg))
            log(kind,positions=msg,duration=float(m.duration))
            if single:
                require(len(queue)<=len(expected) and float(m.duration)==expected_times[len(queue)-1],
                        "command duration mismatch")
        return cb
    def cached(m):
        data={int(v.id):int(v.position) for v in m.servo_state}
        if data!=cache:
            cache.clear()
            cache.update(data)
            log("target_cache",positions=data)
    node.create_subscription(ServosPosition,TOPIC,capture("echo",observed),10)
    node.create_subscription(BusPosition,BUS+"set_position",capture("forwarded",forwarded),10)
    node.create_subscription(ServoStateList,"/controller_manager/servo_states",cached,1)
    stream = None

    def read(previous):
        if enhanced:
            return stream.sample(previous,log)
        return sample(node,client,previous,log)

    read.enhanced_audit = enhanced

    def collect_start():
        if enhanced:
            if suite:
                from deployment.local.phase15_suite import collect_suite_start
                def stationary_check():
                    require(not (args.data/"STOP").exists(), "STOP")
                    require(observed==expected[:len(observed)] and forwarded==expected[:len(forwarded)],
                            "external command")
                    guard_controller(identity["controller"])
                return collect_suite_start(stream, log, stationary_check)
            return stream.collect(log)
        return collect(node,client,log)

    def check():
        require(not (args.data/"STOP").exists(),"STOP")
        if suite and plan:
            require(0<=time.monotonic_ns()-plan["prepared_ns"]<900e9 and
                    (i7 or 0<=time.monotonic_ns()-health["end_ns"]<900e9), "expired suite")
            guard_controller(identity["controller"])
        require(observed==expected[:len(observed)] and forwarded==expected[:len(forwarded)],"external command")
        require(arm.servo_position_pub.get_subscription_count()==2 and
                arm.bus_state_pub.get_subscription_count()==1,"position or stop path missing")
    def cancel(*_):
        raise KeyboardInterrupt("revoked")
    for sig in (signal.SIGINT,signal.SIGTERM,signal.SIGHUP):
        signal.signal(sig,cancel)
    try:
        require(client.wait_for_service(timeout_sec=4),"no vendor readback")
        # Wait for DDS discovery before the first read, never during motion.
        deadline=time.monotonic()+4
        while time.monotonic()<deadline:
            if any(x.node_name=="controller_manager" for x in node.get_subscriptions_info_by_topic(TOPIC)):
                break
            rclpy.spin_once(node,timeout_sec=.05)
        if enhanced:
            stream = Stream(node)
            stream.next(timeout=5)
        # A review prompt invalidates pre-prompt pulses. The suite obtains
        # a fresh five-frame anchor after approval and again before dispatch.
        if not (suite and args.review):
            start,last=collect_start()
        active_graph(node,observe_bus=True)
        require(not observed and not forwarded,"other commands")
        if not args.review:
            paths,cases=preview(tr,start,req,actions)
            plan=dict(identity=identity,initial=start.tolist(),paths=paths,request=req,prepared_ns=time.monotonic_ns())
            pre = args.out if batch is None else args.data/(args.out.name+"-pre")
            if batch is not None:
                pre.mkdir()
            (pre/"plan.json").write_text(json.dumps(plan,indent=2,allow_nan=False))
            (pre/"candidates.json").write_text(json.dumps(cases,allow_nan=False))
            for key,path in paths.items():
                print(key,[x["pulse"] for x in path],flush=True)
            print("DRY_RUN",digest(plan),start,flush=True)
            if batch is None:
                return
            args.review=pre/"plan.json"
            batch.review(plan, tr)
        require(plan["identity"]==identity,"review identity mismatch")
        if taskspace:
            rebuilt,_ = preview(tr,np.array(plan["initial"]),req,actions)
            require(rebuilt==plan["paths"], "changed plan")
        require(0<=time.monotonic_ns()-plan["prepared_ns"]<900e9,"expired plan")
        if enhanced:
            # No stale queue across an interactive approval wait.
            stream.close()
        if batch is None:
            require(input("Type APPROVE plus batch SHA or STOP: ").strip()=="APPROVE "+digest(plan),"revoked")
        require(0<=time.monotonic_ns()-plan["prepared_ns"]<900e9,"expired plan")
        if enhanced:
            stream = Stream(node)
            if suite:
                stream.audit = lambda row: log("matched_feedback",raw=row)
            stream.next(timeout=5)
        if suite:
            # Permission is single use, even on cancellation or an interrupted run.
            with (args.data/("consumed-"+digest(plan))).open("x") as marker:
                marker.write(args.out.name)
        from cable_robot_control.arm_interface import ArmInterface
        from cable_robot_control.safety import ArmLimits
        arm=ArmInterface(node,ArmLimits([1,2,3,4,5],10),topic_timeout_sec=.12)
        log("approved",plan_sha=digest(plan),request=req,physical_stop="supervised power disconnect")
        initial=np.array(plan["initial"])
        last_end=initial
        def validate(p):
            review_path(tr,p,p[:5],region)
            require(abs(p[5]-initial[5])<=4,"gripper drift")
        def pilot_owner():
            # fuser can outlast status freshness. Keep spinning on this thread.
            def pending():
                require(not (args.data/"STOP").exists(), "STOP")
                guard_controller(identity["controller"])
                require(observed==expected==forwarded, "external command")
            pending()
            current = monitored_plan(owner,stream,pending)
            pending()
            require(current == identity["owner"], "RRC changed")
            log("verified_owner", feedback_ns=stream.last[1])

        for index,(stage,path) in enumerate(plan["paths"].items()):
            pilot = single or (chain and stage == "G_pilot")
            if pilot:
                pilot_owner()
            else:
                require(owner()==identity["owner"],"RRC changed")
            active_graph(node,observe_bus=True)
            prior=None
            if chain and (single or stage in visual_cases() or stage in pilot_cases()):
                view = monitored_plan(ready_optics,stream,check) if pilot else visual_checkpoint()
                log("optical_start",stage=stage,**view)
            if suite:
                recovering = stage.startswith("return/")
                verify_runtime(identity, plan, args.review)
                log("case_begin",stage=stage)
            if stage=="T3":
                chunk=interpret_chunk(actions[req["sequence"]])
            if taskspace:
                if not i7:
                    verify(health,identity["owner"],time.monotonic_ns())
                    require(health_file==max(args.data.glob("health*.json"),key=lambda p:p.stat().st_mtime_ns)
                            and digest(json.loads(health_file.read_text()))==identity["health"],
                            "health window changed")
                anchor,last = collect_start()
                require(max(abs(anchor-last_end))<=3, "changed start")
                if single:
                    require(len(path)==1,"single stroke")
                    chain_boundary(tr,anchor,path[0]["start"])
                    spec = {"mode":"full_pose"}
                elif suite:
                    if chain:
                        chain_boundary(tr,anchor,path[0]["start"])
                        build = lambda: plan_case(tr,anchor,specs[stage],region)
                    elif recovering:
                        seconds = specs[stage.split("/",1)[1]]["total_s"]
                        build = lambda: recovery(tr, anchor, initial, region, seconds)
                    else:
                        require(paired(anchor, initial, tr), "untrusted common start")
                        build = lambda: replan(tr,anchor,specs[stage],region,path)
                    trial = monitored_plan(build, stream, check)
                    if chain:
                        if not trial["OFFLINE_IK_PASS"]:
                            log("chain_infeasible",stage=stage,rejection=trial["rejection"])
                            continue
                        chain_review(tr,anchor,trial,path)
                        if "reference" in req:
                            chain_review(tr,anchor,trial,req["reference"][stage])
                    else:
                        check_review(tr,trial["rows"],path)
                    spec = trial["spec"]
                else:
                    spec = req["cases"][index]
                    trial = replan(tr,anchor,spec,region,path)
                if not single:
                    path = trial["rows"]
                    origin = tr.fk(anchor)
                    log("replanned",stage=stage,trial=trial)
            for i,template in enumerate(path):
                if pilot and not i7:
                    # Recheck serial ownership before collecting the final fresh
                    # anchor, never block the dispatch clock on process discovery.
                    pilot_owner()
                if i7:
                    # The checked single-stroke anchor was just collected after owner
                    # and optics discovery. execute_segment still checks freshness.
                    actual=anchor
                elif i==0:
                    actual,last=collect_start()
                else:
                    actual,last=read(last)
                check()
                if taskspace and max(abs(actual-last_end))>3:
                    log("state_drift",previous=last_end.tolist(),actual=actual.tolist())
                require(max(abs(actual-last_end))<=3,"unexpected state drift")
                validate(actual)
                if taskspace:
                    if not pilot:
                        require(owner()==identity["owner"], "RRC changed")
                    else:
                        pid, birth = identity["owner"][:2]
                        require((Path("/proc")/pid/"stat").read_text().split()[21] == birth,
                                "RRC process changed")
                    active_graph(node,observe_bus=True)
                    if i==0:
                        require(max(abs(actual-anchor))<=2,"changed origin")
                    if single:
                        template=relative(tr,actual,specs[stage],region)
                        chain_review(tr,actual,{"rows":[template]},path)
                        origin=tr.fk(actual)
                    goal=np.array(template["goal"])
                    duration=max(template["duration_s"],max(abs(actual[:5]-template["pulse"]))/tr.rate)
                    if suite:
                        require(duration<=template["duration_s"]+1e-9, "suite speed")
                        validate_tube(tr, actual, template, plan["paths"][stage][i], continuous=chain)
                        if chain and "reference" in req:
                            validate_tube(tr,actual,template,req["reference"][stage][i],continuous=True)
                    if "total_s" in spec:
                        require(duration<=template["duration_s"]+1e-9, "matched time would require speedup")
                        from deployment.local.phase15_steps import check_segment
                        check_segment(tr,origin,spec,i,actual,template["pulse"])
                    row=dict(template,start=actual.tolist(),duration_s=duration)
                elif "kind" in req:
                    row=measured_row(tr,actual,stage,template,actions,i)
                    goal=np.array(row["goal"])
                else:
                    if stage=="T2":
                        goal=ik.tcp(np.array(template["witness_rad"]))
                    else:
                        require(template["native"]==actions[req["sequence"]]["values"][i],"native step mismatch")
                        goal=tr.vla_goal(actual,chunk.deltas[i],prior)
                        prior=goal[:3,:3]
                    row=tr.solve(actual,goal)
                target=np.array(row["pulse"])
                review_path(tr,actual,target,region)
                changed=[(j+1,float(v)) for j,v in enumerate(target) if v!=actual[j]]
                if changed:
                    expected.append(("pulse",changed))
                    expected_times.append(row["duration_s"])
                if batch is not None:
                    batch.check_target(actual, row, tr)
                log("validated",stage=stage,index=i,plan=row,feedback_end_ns=last)
                def assess(p):
                    if taskspace:
                        return assess14(p,origin,row,goal,tr,actual,spec["mode"]=="position_only")
                    return classify(target,p,actual,pose_error(goal,tr.fk(p)))
                if single:
                    if cartesian:
                        require(changed and all(1<=j<=4 for j,_ in changed), "arm translation only")
                    elif transfer:
                        require(row["pulse"]==path[0]["pulse"] and changed, "changed transfer")
                    else:
                        require(len(changed)==1 and changed[0][0]==row["joint_id"], "single joint only")
                    if i7:
                        from deployment.local.phase16i_gate import dispatch_checkpoint
                        optical = dispatch_checkpoint()
                    else:
                        optical = visual_checkpoint()
                    require(optical["layout"]==("tag24" if tagged else "staging" if transfer else "pilot"),"invalid visual layout")
                    log("optical_dispatch",stage=stage,**optical)
                if chain and stage == "G_pilot":
                    require(index == i == 0 and len(path) == len(plan["paths"]) == 1
                            and duration == 6 and changed, "pilot must be one nonzero stroke")
                    optical = visual_checkpoint()
                    require(optical["layout"] == "pilot", "pilot layout required")
                    log("optical_dispatch", stage=stage, **optical)
                end,last=execute_segment(arm,adapter,row,np.array(region["arm_pulse"]),actual,last,
                    read,check,log,rate=tr.rate,
                    validate_actual=validate,assess=assess,window_reference=i7)
                require(observed==expected==forwarded,"missing or conflicting command echo")
                log("accepted_segment",stage=stage,index=i,actual=end.tolist(),measured_fk=tr.fk(end).tolist(),
                    measured_rad=tr.q(end).tolist(),**assess(end))
                last_end=end
                if chain:
                    chain_boundary(tr,end,plan["paths"][stage][i]["pulse"])
                    if "reference" in req:
                        chain_boundary(tr,end,req["reference"][stage][i]["pulse"])
            if taskspace:
                result=assess(end)
                if single:
                    log("motion_result",stage=stage,labels=outcomes(True,reached=result["joint_reached"]))
                log("stroke_end",stage=stage,**result)
                if suite:
                    if recovering:
                        require(paired(end, initial, tr), "recovery outside paired start")
                    log("case_end",stage=stage,actual=end.tolist())
                if single:
                    # Remain supervised through the post-motion optical endpoint.
                    settled_ns=time.monotonic_ns()
                    while time.monotonic_ns()-settled_ns < POLICY.post_seconds*1e9:
                        check()
                        rest,last=read(last)
                        validate(rest)
                        require(max(abs(rest-end))<=POLICY.post_rest, "motion after settling")
                        chain_boundary(tr,rest,plan["paths"][stage][0]["pulse"])
                    if i7:
                        try:
                            view=visual_checkpoint()
                        except (ValueError, OSError, KeyError) as exc:
                            log("measurement_invalid",stage=stage,detail=str(exc))
                        else:
                            log("optical_end",stage=stage,**view)
                    else:
                        log("optical_end",stage=stage,**visual_checkpoint())
                    continue
                require(result["position_pass"] and
                        (spec["mode"]=="position_only" or result["full_pose_pass"]),
                        "endpoint outside tolerance; reassess before next stroke")
        log("complete",commands=len(expected))
    except BaseException as exc:
        log("failure",detail=repr(exc))
        raise
    finally:
        time.sleep(.2)
        node.destroy_node()
        if batch is None:
            rclpy.shutdown()


if __name__=="__main__":
    main()
