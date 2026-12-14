"""R3-B RViz and MoveIt/FCL diagnostics using existing scene and collision APIs.

Requires an isolated loopback ROS domain for visualization. Never loads drivers,
MoveGroup controllers, joint command publishers, or vendor bringup.
"""
import argparse
from collections import Counter
from hashlib import sha256
import json
import os
from pathlib import Path
import subprocess
import signal
import sys
import time

import numpy as np
from scipy.spatial.transform import Rotation
import yaml
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/"workspace_analysis/src"))
from workspace_analysis.robot.model import load_model
from workspace_analysis.robot.fk import ForwardKinematics
from workspace_analysis.scene.schema import load_scene


def make_scene(port,out):
    """Simplified synthetic cabinet and aperture, expressed in the measured model base.

    The geometry values are synthetic; the model base frame is nominal URDF only.
    Opening is 30x20 mm, panel 10 mm thick. No plug/cable/contact geometry.
    """
    data=yaml.safe_load((ROOT/"workspace_analysis/config/scenes/synthetic_dev.yaml").read_text())
    scene=data["scene"]
    scene.update(id="r3b_synthetic_port",frames=[dict(id="r3b_synthetic_port/port_frame",parent="base_link",pose=dict(
        position_m=port[:3,3].tolist(),quaternion_xyzw=Rotation.from_matrix(port[:3,:3]).as_quat().tolist()))],
        entities=[dict(id="cabinet",kind="cabinet",frame="r3b_synthetic_port/port_frame",components=["cab_left","cab_right","cab_back"]),
                  dict(id="panel",kind="patch_panel",frame="r3b_synthetic_port/port_frame",components=["panel_top","panel_bottom","panel_left","panel_right"])],
        ports=[dict(id="port_01",entity="panel",frame="r3b_synthetic_port/port_frame",outward_axis_local=[0,0,1],
                    insertion_axis_local=[0,0,-1],key_axis_local=[1,0,0],task_parameters_status="unmeasured")])
    boxes=[("cab_left",[-.16,0,.15],[.02,.32,.30]),("cab_right",[.16,0,.15],[.02,.32,.30]),
           ("cab_back",[0,0,.30],[.34,.32,.02]),
           ("panel_top",[0,.035,0],[.10,.05,.01]),("panel_bottom",[0,-.035,0],[.10,.05,.01]),
           ("panel_left",[-.0325,0,0],[.035,.02,.01]),("panel_right",[.0325,0,0],[.035,.02,.01])]
    scene["frames"].append(dict(id="r3b_synthetic_port/port_01",parent="r3b_synthetic_port/port_frame",
        pose=dict(position_m=[0,0,0],quaternion_xyzw=[1,0,0,0])))
    scene["ports"][0]["frame"]="r3b_synthetic_port/port_01"
    scene["collision_objects"]=[dict(id=name,type="box",parent_frame="r3b_synthetic_port/port_frame",
        pose=dict(position_m=xyz,quaternion_xyzw=[0,0,0,1]),size_m=size) for name,xyz,size in boxes]
    out.write_text(yaml.safe_dump(data,sort_keys=False))
    return load_scene(out)


def collision(model,scene,case,rows,executable,out):
    from workspace_analysis.collision.client import CollisionClient
    fk=ForwardKinematics(model)
    results=[]
    client=CollisionClient(executable,timeout=30)
    try:
        ready=client.initialize(model,scene)
        for row in rows:
            path=np.vstack([case["q0"],row["q_candidate_rad"]])
            queries=[]
            max_fk=0.
            for segment,(a,b) in enumerate(zip(path[:-1],path[1:])):
                count=max(1,int(np.ceil(np.max(abs(b-a))/.02)))
                for fraction in np.linspace(0.,1.,count+1):
                    q=a+fraction*(b-a)
                    reply=client.query(model,q,auxiliary_positions={"r_joint":0.})
                    max_fk=max(max_fk,float(abs(np.array(reply["T_base_to_ee"])-fk(q)).max()))
                    if max_fk>1e-8:raise RuntimeError("MoveIt/PyKDL FK mismatch")
                    queries.append(dict(segment=segment,fraction=float(fraction),decision=reply["decision"],
                        self_collision=reply["self_collision"],environment_collision=reply["environment_collision"],
                        pairs=reply["colliding_pairs"]))
            results.append(dict(mode=row["mode"],sample_count=len(queries),
                self_collision_samples=sum(q["self_collision"] for q in queries),
                environment_collision_samples=sum(q["environment_collision"] for q in queries),
                decisions=dict(Counter(q["decision"] for q in queries)),fk_max_abs_difference=max_fk,
                pair_counts=dict(Counter(p["kind"]+":"+p["first"]+":"+p["second"] for q in queries for p in q["pairs"])),
                samples=queries))
        cleanup=client.close()
    finally:
        client.close()
    acceptance=("NOT_PASSED" if any(r["self_collision_samples"] or r["environment_collision_samples"] for r in results)
                else "UNVERIFIED_GEOMETRY_COVERAGE")
    result=dict(status="SOFTWARE_PASS" if cleanup["exit_normal"] else "ERROR",trajectory_collision_acceptance=acceptance,
        scene="SYNTHETIC",backend_ready=ready,results=results,cleanup=cleanup,
        scope="nominal vendor meshes, raw ACM, r_joint=0; joint interpolation max .02rad sampled only",
        continuous_collision_proof=False,plug_cable_geometry="NOT_MODELED",gazebo="NOT_RUN",
        physical_motion="PHYSICAL_MOTION_NOT_RUN")
    (out/"collision.json").write_text(json.dumps(result,allow_nan=False)+"\n")
    print(json.dumps({k:v for k,v in result.items() if k not in ("backend_ready","results")}),flush=True)
    print(json.dumps([{k:v for k,v in r.items() if k!="samples"} for r in results]),flush=True)


def rviz(model,scene,case,rows,out,snapshot_executable,seconds=0.):
    if os.environ.get("ROS_LOCALHOST_ONLY")!="1" or not 1<=int(os.environ.get("ROS_DOMAIN_ID","0"))<=101:
        raise RuntimeError("Set ROS_LOCALHOST_ONLY=1 and a private ROS_DOMAIN_ID 1..101")
    import rclpy
    from rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy
    from rclpy.node import Node
    from sensor_msgs.msg import JointState
    from visualization_msgs.msg import MarkerArray
    sys.path.insert(0,str(ROOT/"workspace_analysis/ros2/jetrover_idc_visualization"))
    from jetrover_idc_visualization.markers import MarkerSpec,scene_specs,marker_array
    config=yaml.safe_load((ROOT/"workspace_analysis/ros2/jetrover_idc_visualization/config/replay.rviz").read_text())
    vm=config["Visualization Manager"];vm["Global Options"]["Fixed Frame"]="base_link"
    vm["Views"]["Current"]["Target Frame"]="base_link"
    vm["Views"]["Current"]["Distance"]=1.2
    vm["Views"]["Current"]["Focal Point"]={"X":.15,"Y":0.,"Z":.22}
    for display in vm["Displays"]:
        if display["Class"].endswith("RobotModel"):
            display["Description Topic"]["Value"]="/r3b/robot_description"
        if display["Class"].endswith("MarkerArray"):
            display["Topic"]["Value"]="/r3b/markers"
    # One MarkerArray display suffices for cabinet, goals and all trajectories.
    seen=False;displays=[]
    for display in vm["Displays"]:
        if display["Class"].endswith("MarkerArray"):
            if seen:continue
            display["Name"]="R3-B synthetic scene and R2/R3 paths";seen=True
        displays.append(display)
    vm["Displays"]=displays
    rviz_config=out/"r3b.rviz";rviz_config.write_text(yaml.safe_dump(config,sort_keys=False))
    params=out/"robot_params.yaml"
    params.write_text(yaml.safe_dump({"/**":{"ros__parameters":{"robot_description":model.urdf_xml,"use_sim_time":False}}}))
    rclpy.init();node=Node("r3b_offline_visualization")
    qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE)
    markers=node.create_publisher(MarkerArray,"/r3b/markers",qos)
    joints=node.create_publisher(JointState,"/r3b/joint_states",10)
    fk=ForwardKinematics(model)
    display_tool=np.asarray(case.get("T_ee_tcp",np.eye(4)),dtype=float)
    display_tcp=lambda q:fk(q)@display_tool
    specs=list(scene_specs(scene))
    colors=case.get("trajectory_colors",[(.9,.25,.25,1.),(.95,.75,.1,1.),(.2,.7,1.,1.),(.2,1.,.4,1.),(.8,.3,1.,1.)])
    legend_top=case.get("legend_top_z",.38)
    for i,row in enumerate(rows):
        positions=tuple(tuple(display_tcp(q)[:3,3]) for q in row["q_candidate_rad"])
        specs.append(MarkerSpec("r3b_paths",i,"LINE_STRIP",(0,0,0),(0,0,0,1),(.003,0,0),colors[i%len(colors)],positions))
        specs.append(MarkerSpec("r3b_labels",i,"TEXT_VIEW_FACING",(.10,-.24,legend_top-i*.025),(0,0,0,1),
                                (0,0,.015),colors[i%len(colors)],text=row["mode"]))
    for j,row in enumerate(rows):
        failed=tuple(tuple(display_tcp(q)[:3,3]) for q,step in zip(row["q_candidate_rad"],row["steps"])
                     if not step["strict_pose_pass"] or not step.get("stage_task_pass",True))
        if failed:
            specs.append(MarkerSpec("r3b_failed_segments",j,"SPHERE_LIST",(0,0,0),(0,0,0,1),
                                    (.009,.009,.009),(1,.05,.05,.7),failed))
    port=np.array(case["port"])
    specs.append(MarkerSpec("r3b_insertion_axis",0,"ARROW",(0,0,0),(0,0,0,1),(.004,.010,.015),
                           (1,.4,.1,1),tuple(tuple(p) for p in (port[:3,3],port[:3,3]+.06*port[:3,2]))))
    targets=tuple(tuple(np.array(g)[:3,3]) for g in case["goals"])
    specs.append(MarkerSpec("r3b_reference",0,"LINE_STRIP",(0,0,0),(0,0,0,1),(.002,0,0),
                           (1,1,1,.8),targets))
    specs.append(MarkerSpec("r3b_pre_insertion",0,"SPHERE",targets[2],(0,0,0,1),(.010,.010,.010),
                           (.2,1,1,1)))
    specs.append(MarkerSpec("r3b_targets",0,"SPHERE_LIST",(0,0,0),(0,0,0,1),(.006,.006,.006),(1,1,1,1),targets))
    specs.append(MarkerSpec("r3b_notice",0,"TEXT_VIEW_FACING",(.10,-.24,legend_top-.025*len(rows)-.025),(0,0,0,1),(0,0,.015),
                           (1,.8,.4,1),text=case.get("notice_text",("OFFLINE_VLA" if case.get("input_source")=="REAL_VLA_ACTION_REPLAY" else "SYNTHETIC_TASK"))))
    if case.get("stage_schedule"):
        previous=None
        for index,phase in enumerate(case["stage_schedule"]):
            if phase!=previous:
                point=targets[index]
                specs.append(MarkerSpec("r3c_stages",index,"SPHERE",point,(0,0,0,1),(.010,)*3,(.8,.3,1.,1.)))
                specs.append(MarkerSpec("r3c_stage_labels",index,"TEXT_VIEW_FACING",tuple(np.array(point)+[0,0,.015]),(0,0,0,1),(0,0,.009),(.9,.6,1.,1.),text=phase))
            previous=phase
    if case.get("display_orientation_axes"):
        for index in (4,6):
            target=np.array(case["goals"][index])
            poses=[(target,(1.,1.,1.,.8))]+[(display_tcp(row["q_candidate_rad"][index]),colors[j%len(colors)]) for j,row in enumerate(rows)]
            for j,(pose,color) in enumerate(poses):
                ends=tuple(tuple(v) for v in (pose[:3,3],pose[:3,3]+.035*pose[:3,2]))
                specs.append(MarkerSpec("r3d_orientation_axes",index*100+j,"ARROW",(0,0,0),(0,0,0,1),(.0015,.004,.006),color,ends))
                latch_ends=tuple(tuple(v) for v in (pose[:3,3],pose[:3,3]+.022*pose[:3,0]))
                specs.append(MarkerSpec("r3d_latch_axes",index*100+j,"ARROW",(0,0,0),(0,0,0,1),(.001,.003,.005),color,latch_ends))
    if case.get("collision_points"):
        specs.append(MarkerSpec("r3c_collision_samples",0,"SPHERE_LIST",(0,0,0),(0,0,0,1),(.007,)*3,
            (1.,.35,.05,.8),tuple(tuple(v) for v in case["collision_points"])))
    processes=[];logs=[]
    try:
        log=(out/"robot_state_publisher.log").open("w");logs.append(log)
        processes.append(subprocess.Popen(["ros2","run","robot_state_publisher","robot_state_publisher","--ros-args",
            "--params-file",str(params),"-r","joint_states:=/r3b/joint_states","-r","robot_description:=/r3b/robot_description"],stdout=log,stderr=subprocess.STDOUT,start_new_session=True))
        log=(out/"rviz.log").open("w");logs.append(log)
        argv=([str(snapshot_executable),str(rviz_config),str(out/"rviz.png")] if snapshot_executable else ["rviz2","-d",str(rviz_config)])
        viewer=subprocess.Popen(argv,stdout=log,stderr=subprocess.STDOUT,start_new_session=True);processes.append(viewer)
        index=0;started=time.monotonic()
        while (seconds<=0 or time.monotonic()-started<seconds) and viewer.poll() is None:
            stamp=node.get_clock().now().to_msg()
            active_index=(index//10)%len(rows) if case.get("cycle_candidates") else len(rows)-1
            active_row=rows[active_index]
            frame_specs=tuple(specs)
            if case.get("cycle_candidates"):
                frame_specs+=(MarkerSpec("r3c_active",0,"TEXT_VIEW_FACING",(.10,-.24,.18),(0,0,0,1),(0,0,.012),colors[active_index%len(colors)],text="Showing_"+active_row["mode"]),)
            markers.publish(marker_array(frame_specs,"base_link",stamp))
            state=JointState();state.header.stamp=stamp
            q=active_row["q_candidate_rad"][index%10]
            positions=model.joint_positions(q,{"r_joint":0.})
            state.name=list(positions);state.position=[float(v) for v in positions.values()]
            joints.publish(state)
            index+=1
            rclpy.spin_once(node,timeout_sec=.1)
        result=dict(status="SOFTWARE_PASS" if (out/"rviz.png").is_file() and viewer.poll()==0 else "NOT_VERIFIED",
                    screenshot=(out/"rviz.png").is_file(),viewer_exit=viewer.poll(),published_frames=index,
                    domain=os.environ["ROS_DOMAIN_ID"],loopback_only=True,case=case["name"],
                    scope="display only; synthetic TCP and port; no execution authority")
        (out/"rviz_status.json").write_text(json.dumps(result,indent=2)+"\n")
        print(json.dumps(result),flush=True)
    finally:
        for process in reversed(processes):
            # ros2 run is a wrapper: stop the entire group owned by this invocation.
            try:os.killpg(process.pid,signal.SIGTERM)
            except ProcessLookupError:pass
            try:process.wait(timeout=4)
            except subprocess.TimeoutExpired:
                try:os.killpg(process.pid,signal.SIGKILL)
                except ProcessLookupError:pass
                process.wait(timeout=4)
        for log in logs:log.close()
        node.destroy_node();rclpy.shutdown()


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("stage",choices=["rviz","collision"])
    p.add_argument("--experiment",type=Path,required=True)
    p.add_argument("--output-dir",type=Path,required=True)
    p.add_argument("--case",default="idc_d+0.00_yaw+0.00_near")
    p.add_argument("--backend",type=Path)
    p.add_argument("--snapshot-executable",type=Path)
    p.add_argument("--seconds",type=float,default=0.,help="visualization time only; 0 waits until viewer closes")
    args=p.parse_args()
    if args.output_dir.exists():p.error("use a fresh output directory")
    data=json.loads(args.experiment.read_text())
    model=load_model(ROOT/"workspace_analysis/config/workspace.yaml")
    if model.metadata()["expanded_urdf_sha256"]!=data["metadata"]["model"]["expanded_urdf_sha256"]:
        raise RuntimeError("Experiment/model identity mismatch; rerun with exact source binding")
    case=next(c for c in data["cases"] if c["name"]==args.case)
    rows=[r for r in data["rows"] if r["case"]==args.case]
    assert len(rows)==4
    args.output_dir.mkdir(parents=True)
    scene=make_scene(np.array(case["port"]),args.output_dir/"scene.yaml")
    (args.output_dir/"manifest.json").write_text(json.dumps(dict(stage=args.stage,case=case["name"],
        experiment_sha256=sha256(args.experiment.read_bytes()).hexdigest(),
        simulation_script_sha256=sha256(Path(__file__).read_bytes()).hexdigest(),
        model_sha256=model.metadata()["expanded_urdf_sha256"],scene_sha256=scene.canonical_scene_sha256),indent=2)+"\n")
    if args.stage=="rviz":rviz(model,scene,case,rows,args.output_dir,args.snapshot_executable,args.seconds)
    else:
        if args.backend is None:p.error("collision requires --backend")
        collision(model,scene,case,rows,args.backend,args.output_dir)


if __name__=="__main__":main()
