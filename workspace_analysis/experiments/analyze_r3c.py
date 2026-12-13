"""Independent FK/acceptance recheck; preserves the original run and source hashes."""
import argparse,csv,json,sys
from pathlib import Path
from hashlib import sha256
import numpy as np
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/"workspace_analysis/src"));sys.path.insert(0,str(Path(__file__).parent))
from workspace_analysis.robot.model import load_model
from workspace_analysis.retargeting.reference_ik import ReferencePoseIK
from workspace_analysis.retargeting.task_constraints import TaskGeometry,measure_task
from workspace_analysis.retargeting.stage_constraints import load_schedule,evaluate_stage_path
from r3c_common import augment_synthetic_tool
from run_r3b_vendor import evaluate


def main():
    p=argparse.ArgumentParser();p.add_argument('--experiment',type=Path,required=True);p.add_argument('--output-dir',type=Path,required=True);args=p.parse_args()
    if args.output_dir.exists():p.error('fresh output required')
    data=json.loads(args.experiment.read_text());cases={c['name']:c for c in data['cases']}
    base=load_model(ROOT/'workspace_analysis/config/workspace.yaml');cfg=json.loads((ROOT/'workspace_analysis/config/r3c_stages.json').read_text())
    aug,tool,_=augment_synthetic_tool(base,cfg);models={'bare':base,'synthetic':aug}
    maximum=0.;q_delta=0.;rows=[];ablation=[];pose_count=0
    for result in data['results']:
        case=cases[result['case']];model=models[case['tool_kind']];ik=ReferencePoseIK(model,T_ee_tcp=np.array(case['T_ee_tcp']))
        g=TaskGeometry(T_base_port=case['port']);schedule=load_schedule(g)
        expected=sha256(json.dumps(case['goals'],separators=(',',':'),allow_nan=False).encode()).hexdigest()
        assert expected==case['reference_sha256']
        for row in result['rows']:
            steps=evaluate_stage_path(ik,case['goals'],case['q0'],row['q_candidate_rad'],schedule)
            fixed=0
            for previous,fresh,target,q in zip(row['steps'],steps,case['goals'],row['q_candidate_rad']):
                delta=max(abs(previous['position_m']-fresh['position_m']),abs(previous['orientation_rad']-fresh['orientation_rad']))
                maximum=max(maximum,delta);assert delta<1e-10
                assert previous['strict_pose_pass']==fresh['strict_pose_pass'] and previous['stage_task_pass']==fresh['stage_task_pass']
                task=measure_task(ik.tcp(q),target,g)
                fixed+=bool(task['task_constraints_pass'] and fresh['position_m']<=.005)
                pose_count+=1
            row['raw_fixed_task_counter_before_recheck']=row['fixed_task_passed_steps']
            row['fixed_task_passed_steps']=fixed
            row['fixed_task_geometric_complete']=fixed==10
            if row['mode'].startswith('R2'):
                checkcase=dict(case,goals=[np.array(t) for t in case['goals']],q0=np.array(case['q0']),port=np.array(case['port']),stage='B2')
                check=evaluate(ik,checkcase,row['mode'])
                delta=float(abs(np.array(check['q_candidate_rad'])-np.array(row['q_candidate_rad'])).max())
                q_delta=max(q_delta,delta);assert delta<1e-8
                row['solver_step_acceptance']=check['solver_step_acceptance']
            if row['mode']=='R3C_no_relax':
                own=evaluate_stage_path(ik,case['goals'],case['q0'],row['q_candidate_rad'],load_schedule(g,relaxation=1e-9))
                row['own_no_relax_geometric_complete']=all(s['stage_task_pass'] for s in own)
                assert row['own_no_relax_task_complete']==bool(row['solver_success'] and row['own_no_relax_geometric_complete'])
                row['ablation_relaxation_rad']=1e-9;row['relaxation_residual_scale_rad']=.30
            if row['mode'] in ['R3C_no_relax','R3_horizon_matched_R2_weights']:
                ablation.append({k:row.get(k) for k in ['case','mode','strict_complete','stage_complete','own_no_relax_task_complete','own_no_relax_geometric_complete','elapsed_s','cpu_s','solver_success','budget_exhausted','config']})
            row['independent_fk_recheck']='PASS';rows.append(row)
    summary={}
    main_modes=['R2_weighted','R2_position_only','R3_horizon','R3_task','R3C_stage']
    for group in sorted({r['group'] for r in rows}):
        summary[group]={}
        for mode in main_modes:
            subset=[r for r in rows if r['group']==group and r['mode']==mode];cpu=[r['cpu_s'] for r in subset if r['cpu_s'] is not None]
            summary[group][mode]=dict(cases=len(subset),strict_complete=sum(r['strict_complete'] for r in subset),
                stage_complete=sum(r['stage_complete'] for r in subset),stage_geometric_complete=sum(r['stage_geometric_complete'] for r in subset),
                fixed_task_geometric_complete=sum(r['fixed_task_geometric_complete'] for r in subset),
                budget_exhausted=sum(r['budget_exhausted'] for r in subset),mean_s=float(np.mean([r['elapsed_s'] for r in subset])),p95_s=float(np.percentile([r['elapsed_s'] for r in subset],95)),
                cpu_mean_s=None if not cpu else float(np.mean(cpu)),cpu_p95_s=None if not cpu else float(np.percentile(cpu,95)),
                collision_complete=sum(r['collision']['status']=='COLLISION_CHECK_PASS' for r in subset),
                phase_checks={phase:dict(passed=sum(r['phase_checks'][phase]['passed'] for r in subset),steps=sum(r['phase_checks'][phase]['steps'] for r in subset)) for phase in schedule.labels})
    data['metadata']['independent_recheck']=dict(original_experiment_sha256=sha256(args.experiment.read_bytes()).hexdigest(),poses=pose_count,
        maximum_pose_residual_difference=maximum,maximum_r2_candidate_replay_difference=q_delta,
        fixed_counter_correction='The initial diagnostic counter used per-stage tolerances; recomputed here using original fixed TaskGeometry at every step. Optimized candidates and all primary strict/stage acceptance flags are unchanged.',
        script_sha256=sha256(Path(__file__).read_bytes()).hexdigest())
    out=args.output_dir;out.mkdir(parents=True)
    (out/'experiment.json').write_text(json.dumps(data,allow_nan=False)+'\n')
    (out/'summary.json').write_text(json.dumps(summary,indent=2)+'\n');(out/'ablations.json').write_text(json.dumps(ablation,indent=2)+'\n')
    fields=['case','group','mode','input_source','reference_sha256','strict_complete','stage_complete','strict_geometric_complete','stage_geometric_complete','fixed_task_passed_steps','stage_passed_steps','strict_passed_steps','position_max_m','position_mean_m','orientation_max_rad','orientation_mean_rad','axis_max_rad','lateral_max_m','latch_max_rad','joint_margin_min_rad','joint_step_max_rad','second_difference_max_rad','solver_success','solver_status','budget_exhausted','nfev','elapsed_s','cpu_s','baseline_result_reused']
    with (out/'metrics.csv').open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=fields,extrasaction='ignore',lineterminator='\n');w.writeheader();w.writerows(rows)
    (out/'verification.json').write_text(json.dumps(data['metadata']['independent_recheck'],indent=2)+'\n')
    print(json.dumps(data['metadata']['independent_recheck']),flush=True)


if __name__=='__main__':main()
