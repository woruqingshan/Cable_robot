"""Profile the unchanged R3-A baseline; verify cache semantics before timing R3-C."""
from dataclasses import asdict
from hashlib import sha256
from pathlib import Path
import argparse,cProfile,json,pstats,sys,time
import numpy as np
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/"workspace_analysis/src"));sys.path.insert(0,str(Path(__file__).parent))
from workspace_analysis.robot.model import load_model
from workspace_analysis.retargeting.reference_ik import ReferencePoseIK
from workspace_analysis.retargeting.horizon_ik import HorizonIKConfig,solve_horizon
from workspace_analysis.retargeting.task_constraints import TaskGeometry,measure_task
from workspace_analysis.retargeting.stage_constraints import PreparedTaskMetrics,load_schedule
from workspace_analysis.retargeting.stage_ik import solve_stage_horizon
from run_r3b_vendor import make_cases,idc_goals


def main():
    p=argparse.ArgumentParser();p.add_argument('--output-dir',type=Path,required=True);args=p.parse_args()
    if args.output_dir.exists():p.error('fresh output required')
    out=args.output_dir;out.mkdir(parents=True)
    ik=ReferencePoseIK(load_model(ROOT/'workspace_analysis/config/workspace.yaml'))
    cases=make_cases(ik.fk)
    worst=next(c for c in cases if c['name']=='idc_d-0.04_yaw-0.35_near')
    prof=cProfile.Profile();prof.enable();baseline=solve_horizon(ik,worst['goals'],worst['q0'],config=HorizonIKConfig(objective_mode='task_constrained'),task_geometry=TaskGeometry(T_base_port=worst['port']));prof.disable()
    prof.dump_stats(str(out/'fixed_task.prof'));stats=pstats.Stats(prof)
    hotspots=[]
    for (filename,line,function),(primitive,total,self_time,cumulative,callers) in sorted(stats.stats.items(),key=lambda row:row[1][3],reverse=True)[:35]:
        hotspots.append(dict(file=Path(filename).name,line=line,function=function,primitive_calls=primitive,total_calls=total,self_s=self_time,cumulative_s=cumulative))
    anchor=next(c for c in cases if c['name']=='idc_d+0.00_yaw+0.00_near')
    geometry=TaskGeometry(T_base_port=anchor['port']);prepared=PreparedTaskMetrics(geometry);pose=ik.tcp(anchor['q0']);target=anchor['goals'][0]
    a=measure_task(pose,target,geometry);b=prepared.measure(pose,target)
    numeric_difference=max(abs(a[k]-b[k]) for k in ['axis_angle_rad','lateral_error_m','along_axis_m','latch_angle_rad','axial_orientation_error_rad','orientation_relaxation_excess_rad'])
    times={}
    for name,fn in [('original_measure_task',lambda:measure_task(pose,target,geometry)),('prepared_same_metric',lambda:prepared.measure(pose,target))]:
        times[name]=[]
        for _ in range(3):
            t=time.process_time()
            for _ in range(1000):fn()
            times[name].append((time.process_time()-t)/1000)
    pairs=[]
    goals=[ik.tcp(anchor['q0']+np.array([a,0,0,0,0])) for a in [.14,.10,.06,.02]]+anchor['goals'][4:]
    for name,goals in [('axial',anchor['goals']),('free_approach',goals)]:
        schedule=load_schedule(geometry)
        repetitions=[]
        for i in range(3):
            values={}
            for use in ([False,True] if i%2==0 else [True,False]):
                values[str(use)]=solve_stage_horizon(ik,goals,anchor['q0'],schedule,prepared=use)
            x,y=values['False'],values['True']
            delta=float(abs(np.array(x['q_candidate_rad'])-np.array(y['q_candidate_rad'])).max())
            assert delta<1e-5 and (x['strict_complete'],x['task_complete'])==(y['strict_complete'],y['task_complete'])
            repetitions.append(dict(maximum_joint_delta=delta,strict=x['strict_complete'],stage=x['task_complete'],
                original_cpu_s=x['cpu_s'],cached_cpu_s=y['cpu_s'],original_nfev=x['nfev'],cached_nfev=y['nfev']))
        pairs.append(dict(case=name,repetitions=repetitions))
    result=dict(baseline_case=worst['name'],fixed_task_solver=dict(success=baseline['solver_success'],status=baseline['solver_status'],message=baseline['solver_message'],nfev=baseline['nfev'],elapsed_s=baseline['elapsed_s']),
        hotspots=hotspots,cached_metric_maximum_difference=numeric_difference,metric_cpu_s=times,
        vendor_solver_equivalence=pairs,baseline_source_sha256=sha256((ROOT/'workspace_analysis/src/workspace_analysis/retargeting/horizon_ik.py').read_bytes()).hexdigest(),
        scope='isolated single caller but other experiment processes may run; CPU times only, no real-time claim',
        baseline_solver_modified=False,physical_motion='PHYSICAL_MOTION_NOT_RUN')
    (out/'profile.json').write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps(dict(baseline=result['fixed_task_solver'],cached_difference=numeric_difference,solver_pairs=pairs)),flush=True)


if __name__=='__main__':main()
