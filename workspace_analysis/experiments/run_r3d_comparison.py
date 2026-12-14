"""Small front-scene upstream IK comparison; frozen inputs and PyKDL evaluation."""
import argparse,csv,json,sys,time
from contextlib import ExitStack
from dataclasses import asdict
from hashlib import sha256
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'workspace_analysis/src'));sys.path.insert(0,str(Path(__file__).parent))
from workspace_analysis.robot.model import load_model
from workspace_analysis.retargeting.external_ik import ExternalIKClient
from workspace_analysis.retargeting.ik_comparison import IKSequenceRequest,compare_method
from workspace_analysis.retargeting.reference_ik import ReferencePoseIK
from workspace_analysis.retargeting.horizon_ik import build_fixed_references
from workspace_analysis.retargeting.stage_constraints import load_schedule,evaluate_stage_path
from workspace_analysis.retargeting.task_constraints import TaskGeometry
from r3c_common import augment_synthetic_tool,plain
from run_r3b_vendor import idc_goals
from replay_r3b_vla import load_inputs


def request_for(model,tool,case):
    return IKSequenceRequest(model.metadata()['expanded_urdf_sha256'],tuple(case['q0']),
        tuple(tuple(tuple(row) for row in t) for t in case['goals']),tuple(map(tuple,tool)),tuple(map(tuple,model.limits)),
        'base_link','r3d_tcp',load_schedule(TaskGeometry(T_base_port=case['port'])),case['input_source'],case['q0_provenance'])


def build_cases(model,tool,cfg,witness_client):
    ik=ReferencePoseIK(model,T_ee_tcp=tool);anchor=np.array(cfg['anchor_q_rad']);port=ik.tcp(anchor)
    cases=[]
    for name,port_q in [('front_axial_known_fk',anchor),('front_local_yaw_known_fk',anchor+np.array([cfg['compatible_local_joint1_offset_rad'],0,0,0,0]))]:
        local_port=ik.tcp(port_q);previous=anchor;witness=[]
        for goal in idc_goals(local_port):
            result=witness_client.solve(goal,previous)
            if not result['success']:raise RuntimeError('Known-feasible generator could not produce a witness')
            previous=np.array(result['q']);witness.append(previous.tolist())
        # The actual shared reference is FK(witness), not the requested IK goal.
        goals=[ik.tcp(q).tolist() for q in witness]
        cases.append(dict(name=name,group='known_feasible',input_source='KNOWN_FEASIBLE_SYNTHETIC_REFERENCE',
            q0=anchor.tolist(),q0_provenance='EXPLICIT_SYNTHETIC_Q0',port=local_port.tolist(),goals=goals,witness_q_rad=witness))
    first=cases[0]
    alternative=json.loads(json.dumps(first));alternative.update(name='front_axial_known_fk_alternative_q0',q0=cfg['alternative_q0_rad']);cases.append(alternative)
    free=json.loads(json.dumps(first));free['name']='front_free_approach_known_fk'
    for i,a in enumerate([.06,.04,.02,.01]):
        q=np.array(free['witness_q_rad'][i]);q[0]+=a;free['witness_q_rad'][i]=q.tolist();free['goals'][i]=ik.tcp(q).tolist()
    cases.append(free)
    for case in cases:
        check=evaluate_stage_path(ik,case['goals'],case['q0'],case['witness_q_rad'],load_schedule(TaskGeometry(T_base_port=case['port'])))
        assert all(s['strict_pose_pass'] and s['stage_task_pass'] for s in check),'FK witness must meet frozen task rules'
        case['witness_task_verified']=True;case['witness_generation']='official MoveIt KDL then independent vendor PyKDL FK; witness never used as standard solver seed'
    perturbed_port=port.copy();perturbed_port[:3,:3]=Rotation.from_euler('z',cfg['incompatible_port_yaw_rad']).as_matrix()@port[:3,:3]
    cases.append(dict(name='front_axis_perturbation',group='local_perturbation',input_source='PERTURBED_SYNTHETIC_REFERENCE',
        q0=anchor.tolist(),q0_provenance='EXPLICIT_SYNTHETIC_Q0',port=perturbed_port.tolist(),goals=[t.tolist() for t in idc_goals(perturbed_port)],witness_q_rad=None,
        feasibility='UNKNOWN_NOT_PROVEN_BY_SOLVER_FAILURE'))
    roll=idc_goals(port)
    for goal in roll:goal[:3,:3]=Rotation.from_rotvec(cfg['reference_roll_conflict_rad']*port[:3,2]).as_matrix()@goal[:3,:3]
    cases.append(dict(name='front_roll_constraint_conflict',group='local_perturbation',input_source='PERTURBED_SYNTHETIC_REFERENCE',
        q0=anchor.tolist(),q0_provenance='EXPLICIT_SYNTHETIC_Q0',port=port.tolist(),goals=[t.tolist() for t in roll],witness_q_rad=None,
        feasibility='FULL_POSE_AND_TASK_CRITERIA_DIFFER; BOUNDARY_INTERSECTION_REQUIRES_ANALYSIS'))
    replay,source,action_path=load_inputs(ROOT/cfg['vla_config'])
    for sample_name,sample in source['runs'].items():
        for initial in replay['initial_states']:
            for coordinate in replay['coordinate_modes']:
                q0=model.validate_q(initial['q0_rad']);references=build_fixed_references(sample['action'],ik,q0,ik.tcp(q0),np.array(replay['T_target_base_source_base']),mode=coordinate)
                np.testing.assert_array_equal(references['native_action'],sample['action']['values'])
                cases.append(dict(name=f"vla_{sample_name}_{initial['name']}_{coordinate}",group='saved_vla',
                    input_source='REAL_VLA_ACTION_COUNTERFACTUAL_Q0',q0=q0.tolist(),q0_provenance=initial['provenance'],
                    port=port.tolist(),goals=references['target_goals'],references=references,action=sample['action'],witness_q_rad=None,
                    original_observation_q0_available=False,source_ee_state_available=False,frame_map_calibrated=False,
                    stage_provenance='EXPLICIT_SYNTHETIC_NOT_POLICY_INFERRED',port_provenance='SAME_STANDARD_FRONT_PORT_NOT_INFERRED_FROM_ACTION',
                    training_action_interval='UNKNOWN',gripper_physical_mapping='UNKNOWN_NO_COMMAND_GENERATED',
                    perfect_tracking_reference='DIAGNOSTIC_ASSUMPTION_NOT_RECONSTRUCTED_SOURCE_MOTION'))
    for case in cases:
        case.update(T_ee_tcp=tool.tolist(),stage_schedule=list(load_schedule(TaskGeometry(T_base_port=case['port'])).labels),
            calibration_status='SYNTHETIC_UNCALIBRATED',collision='COLLISION_VALIDATION_DEFERRED')
        case['reference_sha256']=request_for(model,tool,case).reference_sha256()
    return cases,dict(action_export_sha256=sha256(action_path.read_bytes()).hexdigest(),historical_source_file_sha256=source['source_sha256'],
        source_image_note=source['source_image_note'],original_41_groups='DEFERRED_DATA_UNAVAILABLE')


def summarize(rows):
    summary={}
    for group in dict.fromkeys(r['group'] for r in rows):
        summary[group]={}
        for method in dict.fromkeys(r['method'] for r in rows):
            subset=[r for r in rows if r['group']==group and r['method']==method]
            if not subset:continue
            summary[group][method]=dict(cases=len(subset),solver_accepted=sum(r['solver_accepted'] for r in subset),
                strict_complete=sum(r['strict_complete'] for r in subset),task_complete=sum(r['task_complete'] for r in subset),
                position_only_complete=sum(r['position_only_complete'] for r in subset),strict_geometric_complete=sum(r['strict_geometric_complete'] for r in subset),
                task_geometric_complete=sum(r['task_geometric_complete'] for r in subset),
                budget_exhausted=sum(r['budget_exhausted'] is True for r in subset),budget_exposure='baseline R3 only; native per-target codes/driver statuses retained separately',
                cpu_mean_s=float(np.mean([r['solver_cpu_s'] for r in subset])),cpu_p95_s=float(np.percentile([r['solver_cpu_s'] for r in subset],95)),
                wall_mean_s=float(np.mean([r['solver_wall_s'] for r in subset])),wall_p95_s=float(np.percentile([r['solver_wall_s'] for r in subset],95)),
                position_max_mm=float(max(r['position_max_m'] for r in subset)*1000),orientation_max_rad=float(max(r['orientation_max_rad'] for r in subset)),
                native_failure_steps=sum(sum(s.get('success') is False for s in r['native']) for r in subset),
                phase_checks={phase:dict(passed=sum(r['phase_checks'][phase]['passed'] for r in subset),steps=sum(r['phase_checks'][phase]['steps'] for r in subset)) for phase in ['Approach','Pre-insertion','Alignment','Insertion','Retraction']})
    return summary


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--backend',type=Path,required=True);p.add_argument('--trac-prefix',type=Path,required=True)
    p.add_argument('--pink-python',type=Path);p.add_argument('--output-dir',type=Path,required=True);p.add_argument('--config',type=Path,default=ROOT/'workspace_analysis/config/r3d_standard_front.json')
    p.add_argument('--diagnostics',action='store_true');p.add_argument('--smoke',action='store_true');args=p.parse_args()
    if args.output_dir.exists():p.error('fresh output required')
    out=args.output_dir;out.mkdir(parents=True);cfg=json.loads(args.config.read_text())
    if cfg['calibration_status']!='SYNTHETIC_UNCALIBRATED':p.error('calibration provenance required')
    base=load_model(ROOT/'workspace_analysis/config/workspace.yaml');model,tool,tool_meta=augment_synthetic_tool(base,json.loads((ROOT/cfg['stage_config']).read_text()))
    rows=[];diagnostics=[]
    with ExitStack() as stack:
        clients={}
        for solver in ['moveit_kdl','trac_ik']+(['pink'] if args.pink_python else []):
            for mode in ['full_pose','position_only']:
                method=solver+'_'+mode
                clients[method]=stack.enter_context(ExternalIKClient(model,tool,solver=solver,mode=mode,backend=args.backend,runtime_prefix=args.trac_prefix,
                    output_dir=out/'native'/method,timeout_s=cfg['external_timeout_s_per_target'],max_iterations=cfg['external_max_iterations'],
                    pink_python=args.pink_python,pink_worker=ROOT/'workspace_analysis/experiments/pink_r3d_worker.py'))
        cases,source_meta=build_cases(model,tool,cfg,clients['moveit_kdl_full_pose'])
        if args.smoke:cases=cases[:1]
        (out/'cases.json').write_text(json.dumps(plain(cases),allow_nan=False)+'\n')
        methods=['R2_weighted','R3_horizon','R3C_stage']+list(clients)
        for case in cases:
            req=request_for(model,tool,case)
            for method in methods:
                row=compare_method(model,req,method,client=clients.get(method));row.update(case=case['name'],group=case['group'],experiment_kind='STANDARD')
                assert row['reference_sha256']==case['reference_sha256'];rows.append(row)
                print(json.dumps({k:row[k] for k in ['case','method','strict_complete','task_complete','solver_accepted','solver_wall_s']}),flush=True)
        if args.diagnostics:
            for case in [c for c in cases if c['name'] in ['front_axial_known_fk','front_axis_perturbation']]:
                for budget in cfg['diagnostic_timeouts_s']:
                    for solver in ['moveit_kdl','trac_ik']+(['pink'] if args.pink_python else []):
                        with ExternalIKClient(model,tool,solver=solver,mode='full_pose',backend=args.backend,runtime_prefix=args.trac_prefix,
                            output_dir=out/'diagnostic_native'/f'{case["name"]}_{solver}_{budget}',timeout_s=budget,max_iterations=500,
                            pink_python=args.pink_python,pink_worker=ROOT/'workspace_analysis/experiments/pink_r3d_worker.py') as client:
                            for seed_name,seed in [('standard',case['q0']),('alternative',cfg['alternative_q0_rad'])]:
                                req=request_for(model,tool,case)
                                row=compare_method(model,req,solver+'_full_pose',client=client,native_initial_seed=seed)
                                row.update(case=case['name'],group=case['group'],experiment_kind='DIAGNOSTIC_ONLY',diagnostic_seed_name=seed_name,diagnostic_seed=seed,diagnostic_budget_s=budget)
                                diagnostics.append(row)
    sources=[Path(__file__),ROOT/'workspace_analysis/src/workspace_analysis/retargeting/external_ik.py',ROOT/'workspace_analysis/src/workspace_analysis/retargeting/ik_comparison.py',ROOT/'workspace_analysis/experiments/pink_r3d_worker.py',ROOT/'workspace_analysis/cpp/ik_bridge/bridge.cpp',args.config]
    metadata=dict(baseline_git_sha='70355d23337f02da3ba4751cf3c62f683c0f777f',model=model.metadata(),tool=tool_meta,source=source_meta,
        config=cfg,source_sha256={str(f.relative_to(ROOT)):sha256(f.read_bytes()).hexdigest() for f in sources},
        hypotheses='KNOWN witnesses verify only nominal kinematics; external full-pose failures do not prove infeasibility',
        collision='COLLISION_VALIDATION_DEFERRED',physical_motion='PHYSICAL_MOTION_NOT_RUN',upstream_methods=list(clients),
        timing='single caller, BLAS threads=1; native process CPU incl TRAC worker threads; process initialization excluded; not real-time control',
        task_essential='same frozen R3-C stages, constraints and acceptance; external adapters do not implement native task constraints; position-only success is separate',
        original_reference_targets_preserved=True)
    (out/'experiment.json').write_text(json.dumps(plain(dict(metadata=metadata,cases=cases,rows=rows,diagnostics=diagnostics)),allow_nan=False)+'\n')
    summary=summarize(rows);(out/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')
    fields=['case','group','method','input_source','q0_provenance','reference_sha256','solver_accepted','strict_complete','task_complete','position_only_complete','strict_geometric_complete','task_geometric_complete','strict_passed_steps','task_passed_steps','position_max_m','position_mean_m','orientation_max_rad','orientation_mean_rad','axis_max_rad','lateral_max_m','latch_max_rad','joint_margin_min_rad','joint_step_max_rad','second_difference_max_rad','budget_exhausted','solver_cpu_s','solver_wall_s','parent_wall_s','collision']
    with (out/'metrics.csv').open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=fields,extrasaction='ignore',lineterminator='\n');w.writeheader();w.writerows(rows)
    print(json.dumps(summary),flush=True)


if __name__=='__main__':main()
