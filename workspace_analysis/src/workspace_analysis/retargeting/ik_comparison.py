"""Common inputs and independent evaluation; existing solvers stay unchanged."""
from dataclasses import dataclass,asdict
from hashlib import sha256
import json,time
import numpy as np
from .reference_ik import ReferencePoseIK,IKConfig
from .horizon_ik import solve_horizon,HorizonIKConfig
from .stage_ik import solve_stage_horizon
from .stage_constraints import evaluate_stage_path,StageSchedule
from ..geometry.se3 import validate_transform


@dataclass(frozen=True)
class IKSequenceRequest:
    model_sha256:str
    q0:tuple
    targets:tuple
    T_ee_tcp:tuple
    joint_limits:tuple
    source_frame:str
    target_frame:str
    schedule:StageSchedule
    input_source:str
    q0_provenance:str

    def validated(self,model):
        if model.metadata()['expanded_urdf_sha256']!=self.model_sha256:raise ValueError('request/model mismatch')
        if (self.source_frame,self.target_frame)!=('base_link','r3d_tcp'):raise ValueError('unresolved reference frames')
        if self.input_source not in ('KNOWN_FEASIBLE_SYNTHETIC_REFERENCE','PERTURBED_SYNTHETIC_REFERENCE','REAL_VLA_ACTION_COUNTERFACTUAL_Q0'):raise ValueError('unverified source')
        if self.input_source=='REAL_VLA_ACTION_COUNTERFACTUAL_Q0' and 'COUNTERFACTUAL' not in self.q0_provenance:raise ValueError('matched VLA q0 unavailable')
        if not isinstance(self.schedule,StageSchedule):raise ValueError('explicit constraints required')
        model.validate_q(self.q0);validate_transform(self.T_ee_tcp)
        if not np.array_equal(np.array(self.joint_limits),model.limits):raise ValueError('joint-limit contract mismatch')
        targets=np.array([validate_transform(t) for t in self.targets],copy=True)
        if targets.shape!=(10,4,4):raise ValueError('complete ten-step reference required')
        targets.setflags(write=False);return targets

    def reference_sha256(self):
        return sha256(json.dumps(self.targets,separators=(',',':'),allow_nan=False).encode()).hexdigest()


def compare_method(model,request,method,*,client=None,baseline_max_nfev=None,native_initial_seed=None):
    targets=request.validated(model);q0=model.validate_q(request.q0)
    ik=ReferencePoseIK(model,T_ee_tcp=request.T_ee_tcp,config=IKConfig())
    started=time.perf_counter();cpu=time.process_time();native=[];identity={};config={}
    if method=='R2_weighted':
        previous=q0;q=[]
        for goal in targets:
            answer=ik.solve(goal,previous);previous=np.array(answer.q_rad);q.append(previous)
            native.append(dict(accepted=answer.accepted,success=None,termination_reason_exposed=False,
                failure_reason=answer.failure_reason,nfev=answer.nfev,wall_s=answer.elapsed_s))
        accepted=all(s['accepted'] for s in native);budget=None;config=asdict(ik.config)
        identity=dict(solver='frozen_R2_SciPy_least_squares',mode='full_pose_weighted',native_task_constraints=False)
    elif method in ('R3_horizon','R3C_stage'):
        cfg=HorizonIKConfig(objective_mode='task_constrained' if method=='R3C_stage' else 'weighted_orientation',max_nfev=120 if baseline_max_nfev is None else baseline_max_nfev)
        if method=='R3_horizon':answer=solve_horizon(ik,targets,q0,config=cfg)
        else:answer=solve_stage_horizon(ik,targets,q0,request.schedule,config=cfg)
        q=answer['q_candidate_rad'];accepted=answer['solver_success'];budget=bool(not accepted and answer['solver_status']==0)
        native=[{k:answer.get(k) for k in ['solver_success','solver_status','solver_message','nfev','njev','residual_evaluations','elapsed_s']}]
        config=asdict(cfg);identity=dict(solver=method,mode='task_constrained' if method=='R3C_stage' else 'full_pose_weighted',native_task_constraints=method=='R3C_stage')
    else:
        if client is None or client.model.metadata()['expanded_urdf_sha256']!=request.model_sha256:raise ValueError('matching native client required')
        if not np.array_equal(client.ik.tool,np.array(request.T_ee_tcp)):raise ValueError('native tool mismatch')
        previous=q0 if native_initial_seed is None else model.validate_q(native_initial_seed);q=[]
        for goal in targets:
            answer=client.solve(goal,previous);native.append(answer);previous=model.validate_q(answer['q']);q.append(previous)
        accepted=all(s['success'] for s in native);budget=None
        identity=client.identity;config=dict(timeout_s=identity['timeout_s'],max_iterations=identity['max_iterations'],continuation='previous native candidate; failed native solve retains previous valid seed')
    parent_wall=time.perf_counter()-started;parent_cpu=time.process_time()-cpu
    steps=evaluate_stage_path(ik,targets,q0,q,request.schedule)
    q=np.array(q);dq=np.diff(np.vstack([q0,q]),axis=0);d2=np.diff(dq,axis=0)
    p=[s['position_m'] for s in steps];r=[s['orientation_rad'] for s in steps]
    limits=model.limits
    full_geom=all(s['strict_pose_pass'] for s in steps);task_geom=all(s['stage_task_pass'] for s in steps)
    external=client is not None and method not in ('R2_weighted','R3_horizon','R3C_stage')
    solve_cpu=sum(s['cpu_s'] for s in native) if external else parent_cpu
    solve_wall=sum(s['wall_s'] for s in native) if external else parent_wall
    phases={p:dict(steps=sum(s['phase']==p for s in steps),passed=sum(s['phase']==p and s['stage_task_pass'] for s in steps)) for p in dict.fromkeys(request.schedule.labels)}
    return dict(method=method,input_source=request.input_source,q0_provenance=request.q0_provenance,reference_sha256=request.reference_sha256(),
        q_candidate_rad=q.tolist(),steps=steps,native=native,solver_accepted=bool(accepted),native_termination_exposed=method!='R2_weighted',
        strict_geometric_complete=full_geom,task_geometric_complete=task_geom,strict_complete=bool(accepted and full_geom),task_complete=bool(accepted and task_geom),
        position_only_complete=bool(accepted and all(x<=.005 for x in p)),strict_passed_steps=sum(s['strict_pose_pass'] for s in steps),task_passed_steps=sum(s['stage_task_pass'] for s in steps),
        position_max_m=max(p),position_mean_m=float(np.mean(p)),orientation_max_rad=max(r),orientation_mean_rad=float(np.mean(r)),
        axis_max_rad=max(s['task']['axis_angle_rad'] for s in steps),lateral_max_m=max(s['task']['lateral_error_m'] for s in steps),latch_max_rad=max(s['task']['latch_angle_rad'] for s in steps),
        joint_margin_min_rad=float(np.minimum(q-limits[:,0],limits[:,1]-q).min()),joint_step_max_rad=float(abs(dq).max()),second_difference_max_rad=float(abs(d2).max()),
        phase_checks=phases,budget_exhausted=budget,solver_wall_s=solve_wall,solver_cpu_s=solve_cpu,parent_wall_s=parent_wall,parent_cpu_s=parent_cpu,
        solver_identity=identity,solver_configuration=config,strict_thresholds=dict(position_m=.005,orientation_rad=.10),
        collision='COLLISION_VALIDATION_DEFERRED',physical_motion='PHYSICAL_MOTION_NOT_RUN')
