"""R3-C full factorial kinematic comparisons plus raw/reviewed Native path checks."""
import argparse
from collections import Counter
from concurrent.futures import ProcessPoolExecutor,as_completed
from dataclasses import asdict
from hashlib import sha256
import csv,json,multiprocessing,os,sys,time
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/"workspace_analysis/src"));sys.path.insert(0,str(Path(__file__).parent))
from workspace_analysis.robot.model import load_model
from workspace_analysis.retargeting.reference_ik import ReferencePoseIK,IKConfig
from workspace_analysis.retargeting.horizon_ik import HorizonIKConfig,solve_horizon
from workspace_analysis.retargeting.task_constraints import TaskGeometry
from workspace_analysis.retargeting.stage_constraints import load_schedule,evaluate_stage_path,PreparedTaskMetrics
from workspace_analysis.retargeting.stage_ik import solve_stage_horizon
from workspace_analysis.collision.client import CollisionClient
from workspace_analysis.collision.fixed_assembly_review import fixed_assembly_semantic
from r3c_common import augment_synthetic_tool,plain
from run_r3b_vendor import idc_goals,evaluate
from inspect_r3b_simulation import make_scene

MAIN_MODES=("R2_weighted","R2_position_only","R3_horizon","R3_task","R3C_stage")
_GLOBAL={}


def initialize(backend,out):
    cfg=json.loads((ROOT/"workspace_analysis/config/r3c_stages.json").read_text())
    base=load_model(ROOT/"workspace_analysis/config/workspace.yaml")
    augmented,tool,tool_meta=augment_synthetic_tool(base,cfg)
    _GLOBAL.update(base=base,augmented=augmented,tool=tool,tool_meta=tool_meta,backend=backend,out=Path(out))


def build_cases(baseline_dir):
    base=load_model(ROOT/"workspace_analysis/config/workspace.yaml")
    cfg=json.loads((ROOT/"workspace_analysis/config/r3c_stages.json").read_text())
    augmented,tool,tool_meta=augment_synthetic_tool(base,cfg)
    ik=ReferencePoseIK(augmented,T_ee_tcp=tool)
    anchor=np.array([0.,-.4,1.2,np.pi/2-.8,0.]);port0=ik.tcp(anchor)
    cases=[]
    for name,folder,stage in [("r3b18","vendor","B2"),("real_vla","vla","B2A")]:
        data=json.loads((baseline_dir/folder/"experiment.json").read_text())
        for c in data["cases"]:
            if c["stage"]!=stage:continue
            row=dict(c);row.update(group=name,tool_kind="bare",T_ee_tcp=np.eye(4).tolist(),input_source="REAL_VLA_ACTION_REPLAY" if name=="real_vla" else "SYNTHETIC_TASK_REFERENCE")
            row["baseline_rows"]={r["mode"]:r for r in data["rows"] if r["case"]==c["name"]}
            cases.append(row)
    initial={"near":anchor,"joint3_limit":np.array([0.,-1.1,2.06,1.16,0.]),"alternative":np.array([.15,-.7,1.4,.35,.1])}
    for distance in [-.04,-.02,0.,.04,.08]:
        for yaw in [-.35,-.175,0.,.175,.35]:
            port=port0.copy();port[:3,3]+=distance*port0[:3,2];port[:3,:3]=Rotation.from_euler("z",yaw).as_matrix()@port0[:3,:3]
            for initial_name,q0 in initial.items():
                cases.append(dict(name=f"grid_d{distance:+.3f}_y{yaw:+.3f}_{initial_name}",group="tool_grid75",tool_kind="synthetic",q0=q0.tolist(),
                    port=port.tolist(),goals=[g.tolist() for g in idc_goals(port)],T_ee_tcp=tool.tolist(),input_source="SYNTHETIC_TASK_REFERENCE",
                    distance_m=distance,yaw_rad=yaw,initial=initial_name))
    for yaw in [0.,.175]:
        for initial_name,q0 in initial.items():
            port=port0.copy();port[:3,:3]=Rotation.from_euler("z",yaw).as_matrix()@port[:3,:3]
            goals=[ik.tcp(anchor+np.array([a,0,0,0,0])) for a in [.14,.10,.06,.02]]+idc_goals(port)[4:]
            cases.append(dict(name=f"free_approach_y{yaw:+.3f}_{initial_name}",group="mixed6",tool_kind="synthetic",q0=q0.tolist(),port=port.tolist(),
                goals=[g.tolist() for g in goals],T_ee_tcp=tool.tolist(),input_source="SYNTHETIC_TASK_REFERENCE",initial=initial_name,yaw_rad=yaw))
    for name,q0 in [("near",anchor),("tight_limit",np.array([0.,-1.1,2.085,1.16,0.]))]:
        goals=idc_goals(port0)
        for goal in goals:goal[:3,:3]=Rotation.from_rotvec(.25*port0[:3,2]).as_matrix()@goal[:3,:3]
        cases.append(dict(name="roll25_"+name,group="roll2",tool_kind="synthetic",q0=q0.tolist(),port=port0.tolist(),goals=[g.tolist() for g in goals],
            T_ee_tcp=tool.tolist(),input_source="SYNTHETIC_TASK_REFERENCE",initial=name))
    # A cabinet obstruction fixture is an additional comparison on the same targets.
    for name in ["free_approach_y+0.000_near","roll25_near"]:
        source=next(c for c in cases if c["name"]==name)
        c=json.loads(json.dumps(source));c["name"]+="_blocked";c["group"]="obstacle2";c["extra_obstacle"]=True;cases.append(c)
    for case in cases:
        case["stage_schedule"]=["Approach","Approach","Pre-insertion","Pre-insertion","Alignment","Insertion","Insertion","Retraction","Retraction","Retraction"]
        case["reference_sha256"]=sha256(json.dumps(case["goals"],separators=(",",":"),allow_nan=False).encode()).hexdigest()
        case["q0_provenance"]=case.get("q0_provenance","EXPLICIT_SYNTHETIC_INITIAL_STATE")
    assert len(cases)==111
    return cases,tool_meta


def compact_metrics(ik,case,q,outcome,mode,wall,cpu):
    geometry=TaskGeometry(T_base_port=case["port"])
    schedule=load_schedule(geometry)
    steps=evaluate_stage_path(ik,case["goals"],case["q0"],q,schedule)
    positions=[s["position_m"] for s in steps];rotations=[s["orientation_rad"] for s in steps]
    q=np.array(q);q0=np.array(case["q0"]);dq=np.diff(np.vstack([q0,q]),axis=0);d2=np.diff(dq,axis=0)
    limits=ik.limits;margin=np.minimum(q-limits[:,0],limits[:,1]-q)
    success=outcome.get("solver_success")
    if success is None:termination=all(outcome.get("solver_step_acceptance",[False]))
    else:termination=success
    strict=all(s["strict_pose_pass"] for s in steps)
    task=all(s["stage_task_pass"] for s in steps)
    return dict(case=case["name"],group=case["group"],mode=mode,input_source=case["input_source"],
        reference_sha256=case["reference_sha256"],q_candidate_rad=q.tolist(),steps=steps,
        strict_geometric_complete=strict,strict_complete=bool(termination and strict),
        stage_geometric_complete=task,stage_complete=bool(termination and task),
        stage_passed_steps=sum(s["stage_task_pass"] for s in steps),strict_passed_steps=sum(s["strict_pose_pass"] for s in steps),
        phase_checks={phase:dict(steps=sum(s["phase"]==phase for s in steps),passed=sum(s["phase"]==phase and s["stage_task_pass"] for s in steps)) for phase in set(schedule.labels)},
        fixed_task_passed_steps=sum(s["task"]["axis_angle_rad"]<=.10 and s["task"]["lateral_error_m"]<=.005 and s["task"]["latch_angle_rad"]<=.15 and s["task"]["axial_orientation_error_rad"]<=.30+1e-6 and s["position_m"]<=.005 for s in steps),
        solver_step_acceptance=outcome.get("solver_step_acceptance"),
        position_max_m=max(positions),position_mean_m=float(np.mean(positions)),orientation_max_rad=max(rotations),orientation_mean_rad=float(np.mean(rotations)),
        axis_max_rad=max(s["task"]["axis_angle_rad"] for s in steps),lateral_max_m=max(s["task"]["lateral_error_m"] for s in steps),
        latch_max_rad=max(s["task"]["latch_angle_rad"] for s in steps),joint_margin_min_rad=float(margin.min()),joint_step_max_rad=float(abs(dq).max()),
        second_difference_max_rad=float(abs(d2).max()),solver_success=success,solver_status=outcome.get("solver_status"),solver_message=outcome.get("solver_message"),
        budget_exhausted=bool(success is False and outcome.get("solver_status",0)==0),nfev=outcome.get("nfev"),elapsed_s=wall,cpu_s=cpu,
        config=outcome.get("config"),physical_motion="PHYSICAL_MOTION_NOT_RUN")


def check_collision(client,model,ik,case,row):
    qpath=np.vstack([case["q0"],row["q_candidate_rad"]]);counter=Counter();raw=reviewed=environment=0;points=[];first=None;query_count=0;max_fk=0.;dense_task=0;dense_checks=0
    schedule=load_schedule(TaskGeometry(T_base_port=case["port"]))
    for segment,(a,b) in enumerate(zip(qpath[:-1],qpath[1:])):
        count=max(1,int(np.ceil(np.max(abs(b-a))/.04)))
        rule=schedule.rules[segment];cache=PreparedTaskMetrics(rule.geometry)
        for u in np.linspace(0,1,count+1):
            q=a+u*(b-a);reply=client.query(model,q,auxiliary_positions={"r_joint":0.})
            if reply["pairs_may_be_truncated"] or reply["semantic_pair_list_may_be_truncated"]:raise RuntimeError("truncated collision pairs")
            query_count+=1;raw+=reply["raw_self_collision"];reviewed+=reply["semantic_self_collision"];environment+=reply["environment_collision"]
            if query_count==1:max_fk=float(abs(np.array(reply["T_base_to_ee"])@ik.tool-ik.tcp(q)).max());assert max_fk<1e-8
            for p in reply["colliding_pairs"]:counter[p["kind"]+":"+p["first"]+":"+p["second"]]+=1
            if (reply["semantic_self_collision"] or reply["environment_collision"]) and first is None:first=dict(segment=segment,fraction=float(u),q=q.tolist(),raw_pairs=reply["colliding_pairs"],reviewed_pairs=reply["semantic_blocking_pairs"])
            if len(points)<40 and reply["environment_collision"]:
                points.extend(c["position_base_m"] for c in reply["contacts_base"] if c["kind"]=="environment")
            # Dense axis/lateral/latch screening, assigned to destination-step stage.
            if any(c in rule.active for c in ["axis","lateral","latch"]):
                actual=np.array(reply["T_base_to_ee"])@ik.tool;m=cache.measure(actual,np.array(case["goals"][segment]),rotvec=np.zeros(3))
                bad=("axis" in rule.active and m["axis_angle_rad"]>rule.geometry.axis_tolerance_rad or
                     "lateral" in rule.active and m["lateral_error_m"]>rule.geometry.lateral_tolerance_m or
                     "latch" in rule.active and m["latch_angle_rad"]>rule.geometry.latch_tolerance_rad)
                dense_checks+=1;dense_task+=bool(bad)
    return dict(status="COLLISION_CHECK_NOT_PASSED" if reviewed or environment else "UNVERIFIED_REMAINING_MODEL_COVERAGE",samples=query_count,
        raw_self_samples=raw,reviewed_self_samples=reviewed,environment_samples=environment,
        first_blocking=first,pair_counts=dict(counter),points_base_m=points[:40],fk_max_abs_difference=max_fk,
        sampled_alignment_checks=dense_checks,sampled_alignment_failures=dense_task,
        max_joint_step_rad=.04,interpolation_task_rule="destination stage axis/lateral/latch only; direction checked at endpoints",continuous_safety_proof=False)


def run_case(case):
    case=dict(case);case['goals']=[np.asarray(t,dtype=float) for t in case['goals']];case['port']=np.asarray(case['port'],dtype=float);case['q0']=np.asarray(case['q0'],dtype=float)
    model=_GLOBAL["base"] if case["tool_kind"]=="bare" else _GLOBAL["augmented"]
    tool=np.array(case["T_ee_tcp"]);ik=ReferencePoseIK(model,T_ee_tcp=tool,config=IKConfig())
    geometry=TaskGeometry(T_base_port=case["port"]);schedule=load_schedule(geometry)
    rows=[]
    modes=list(MAIN_MODES)
    selected=case["name"] in ['grid_d+0.000_y+0.000_near','grid_d+0.000_y+0.175_near','free_approach_y+0.000_near','roll25_near']
    if selected:modes+=['R3C_no_relax','R3_horizon_matched_R2_weights']
    for mode in modes:
        start=time.perf_counter();cpu=time.process_time()
        baseline=case.get("baseline_rows",{}).get(mode)
        if baseline is not None:
            outcome=baseline;q=baseline["q_candidate_rad"];wall=baseline["elapsed_s"];cpu_used=None
        elif mode in ['R2_weighted','R2_position_only']:
            outcome=evaluate(ik,dict(case,stage="B2"),mode);q=outcome["q_candidate_rad"];wall=time.perf_counter()-start;cpu_used=time.process_time()-cpu
        elif mode.startswith('R3C'):
            chosen=load_schedule(geometry,relaxation=1e-9) if mode=='R3C_no_relax' else schedule
            outcome=solve_stage_horizon(ik,case["goals"],case["q0"],chosen);q=outcome["q_candidate_rad"];wall=time.perf_counter()-start;cpu_used=time.process_time()-cpu
        else:
            cfg=HorizonIKConfig(objective_mode="task_constrained" if mode=="R3_task" else "weighted_orientation")
            if mode=='R3_horizon_matched_R2_weights':cfg=HorizonIKConfig(orientation_weight=8.,continuity_weight=.4,smoothness_weight=0.)
            outcome=solve_horizon(ik,case["goals"],case["q0"],config=cfg,task_geometry=geometry);q=outcome["q_candidate_rad"];wall=time.perf_counter()-start;cpu_used=time.process_time()-cpu
        row=compact_metrics(ik,case,q,outcome,mode,wall,cpu_used)
        if mode=='R3C_no_relax':
            # Keep main schedule comparison and own no-relax acceptance distinct.
            row['own_no_relax_task_complete']=outcome['task_complete']
        row['baseline_result_reused']=baseline is not None
        rows.append(row)
    directory=_GLOBAL['out']/'scenes'/case['name'];directory.mkdir(parents=True)
    scene=make_scene(np.array(case['port']),directory/'scene.yaml')
    if case.get('extra_obstacle'):
        import yaml
        from workspace_analysis.scene.schema import load_scene
        path=directory/'scene.yaml';data=yaml.safe_load(path.read_text())
        point=np.array(case['goals'][1])[:3,3]
        data['scene']['collision_objects'].append(dict(id='r3c_cabinet_obstruction',type='box',parent_frame='base_link',
            pose=dict(position_m=point.tolist(),quaternion_xyzw=[0,0,0,1]),size_m=[.05,.05,.05]))
        path.write_text(yaml.safe_dump(data,sort_keys=False));scene=load_scene(path)
    semantic=fixed_assembly_semantic(model)
    with CollisionClient(_GLOBAL['backend'],timeout=30) as client:
        ready=client.initialize(model,scene,semantic=semantic)
        for row in rows:row['collision']=check_collision(client,model,ik,case,row)
        cleanup=client.close()
    return dict(case=case['name'],rows=rows,model_metadata=model.metadata(),scene_sha256=scene.canonical_scene_sha256,
        native_identity=ready['identity'],cleanup=cleanup)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--baseline-dir',type=Path,required=True);p.add_argument('--output-dir',type=Path,required=True)
    p.add_argument('--backend',type=Path,required=True);p.add_argument('--workers',type=int,default=3);p.add_argument('--smoke',action='store_true')
    args=p.parse_args()
    if args.output_dir.exists():p.error('fresh output directory required')
    cases,tool_meta=build_cases(args.baseline_dir)
    if args.smoke:cases=[next(c for c in cases if c['name']=='grid_d+0.000_y+0.000_near')]
    out=args.output_dir;out.mkdir(parents=True)
    (out/'cases.json').write_text(json.dumps(plain(cases),allow_nan=False)+'\n')
    results=[]
    with ProcessPoolExecutor(max_workers=args.workers,mp_context=multiprocessing.get_context('spawn'),initializer=initialize,initargs=(str(args.backend),str(out))) as pool:
        futures={pool.submit(run_case,c):c['name'] for c in cases}
        for f in as_completed(futures):
            result=f.result();results.append(result)
            print(json.dumps(dict(case=result['case'],summary=[dict(mode=r['mode'],strict=r['strict_complete'],stage=r['stage_complete'],time_s=r['elapsed_s'],collision=r['collision']['status']) for r in result['rows']])),flush=True)
    results.sort(key=lambda r:r['case']);rows=[r for result in results for r in result['rows']]
    metadata=dict(source='REAL_VENDOR_MODEL_SYNTHETIC_TASKS_AND_SEPARATE_REAL_VLA_REPLAY',tool=tool_meta,workers=args.workers,
        cpu_timing='per-process CPU time; wall times under independent parallel case scheduling, not realtime benchmark',
        strict_thresholds=dict(position_m=.005,orientation_rad=.10),collision_step_rad=.04,baseline_step_rad=.02,
        r2_solver_termination='not separately exposed; original accepted flags retained in C0, aggregate acceptance is conservative',
        algorithm_baselines_unchanged=True,physical_motion='PHYSICAL_MOTION_NOT_RUN',
        source_sha256={f.name:sha256(f.read_bytes()).hexdigest() for f in [Path(__file__),ROOT/'workspace_analysis/config/r3c_stages.json',ROOT/'workspace_analysis/src/workspace_analysis/retargeting/stage_ik.py',ROOT/'workspace_analysis/src/workspace_analysis/retargeting/stage_constraints.py']})
    (out/'experiment.json').write_text(json.dumps(dict(metadata=metadata,cases=plain(cases),results=results),allow_nan=False)+'\n')
    fields=['case','group','mode','input_source','reference_sha256','strict_complete','stage_complete','strict_geometric_complete','stage_geometric_complete','stage_passed_steps','strict_passed_steps','position_max_m','position_mean_m','orientation_max_rad','orientation_mean_rad','axis_max_rad','lateral_max_m','latch_max_rad','joint_margin_min_rad','joint_step_max_rad','second_difference_max_rad','solver_success','solver_status','budget_exhausted','nfev','elapsed_s','cpu_s','baseline_result_reused']
    with (out/'metrics.csv').open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=fields,extrasaction='ignore',lineterminator='\n');w.writeheader();w.writerows(rows)
    summary={}
    for group in sorted({r['group'] for r in rows}):
        summary[group]={}
        for mode in MAIN_MODES:
            subset=[r for r in rows if r['group']==group and r['mode']==mode]
            cpu=[r['cpu_s'] for r in subset if r['cpu_s'] is not None]
            summary[group][mode]=dict(cases=len(subset),strict_complete=sum(r['strict_complete'] for r in subset),stage_complete=sum(r['stage_complete'] for r in subset),
                stage_geometric_complete=sum(r['stage_geometric_complete'] for r in subset),budget_exhausted=sum(r['budget_exhausted'] for r in subset),
                mean_s=float(np.mean([r['elapsed_s'] for r in subset])),p95_s=float(np.percentile([r['elapsed_s'] for r in subset],95)),
                cpu_mean_s=None if not cpu else float(np.mean(cpu)),collision_complete=sum(r['collision']['status']=='COLLISION_CHECK_PASS' for r in subset))
    (out/'summary.json').write_text(json.dumps(summary,indent=2)+'\n');print(json.dumps(summary),flush=True)


if __name__=='__main__':main()
