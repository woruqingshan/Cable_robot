"""Independent R3-C joint-bounded stage-aware horizon optimizer; R3-A stays frozen."""
from dataclasses import asdict
from time import perf_counter,process_time
import numpy as np
from scipy.optimize import least_squares
from scipy.sparse import lil_matrix
from scipy.spatial.transform import Rotation
from ..geometry.se3 import validate_transform
from .horizon_ik import HorizonIKConfig
from .stage_constraints import StageSchedule,PreparedTaskMetrics,evaluate_stage_path


class StageHorizonProblem:
    def __init__(self,ik,targets,q0,schedule,config,*,prepared=True):
        if not isinstance(schedule,StageSchedule):raise ValueError("validated explicit schedule required")
        self.targets=np.array([validate_transform(t) for t in targets],copy=True)
        if self.targets.shape!=(10,4,4):raise ValueError("ten frozen references required")
        self.targets.setflags(write=False)
        self.ik=ik;self.q0=ik.model.validate_q(q0);self.schedule=schedule;self.config=config
        if len(self.q0)!=5:raise ValueError("five bounded joints required")
        self.metrics=[PreparedTaskMetrics(r.geometry) for r in schedule.rules]
        self.prepared=prepared
        self.evaluations=0

    def residual(self,flat):
        self.evaluations+=1
        q=flat.reshape(10,5);cfg=self.config
        poses=[self.ik.tcp(angles) for angles in q]
        initial=self.ik.tcp(self.q0)
        pose_parts=[];task_parts=[]
        for t,(actual,target,rule,cache) in enumerate(zip(poses,self.targets,self.schedule.rules,self.metrics)):
            rv=Rotation.from_matrix(target[:3,:3]@actual[:3,:3].T).as_rotvec()
            if self.prepared:m=cache.measure(actual,target,rv)
            else:
                from .task_constraints import measure_task
                m=measure_task(actual,target,rule.geometry)
            axial=float(rv@cache.axis)
            if "relaxation" in rule.active:
                excess=np.sign(axial)*max(abs(axial)-rule.geometry.orientation_relaxation_rad,0.)
                rv=rv-axial*cache.axis+excess*cache.axis
            pose_parts.extend([np.sqrt(cfg.position_weight)*(actual[:3,3]-target[:3,3])/cfg.position_scale_m,
                np.sqrt(cfg.orientation_weight)*rv/cfg.orientation_scale_rad])
            g=rule.geometry;w=rule.weights
            values=[np.sqrt(w.axis)*max(m["axis_angle_rad"]-g.axis_tolerance_rad,0.)/g.axis_tolerance_rad,
                np.sqrt(w.lateral)*max(m["lateral_error_m"]-g.lateral_tolerance_m,0.)/g.lateral_tolerance_m,
                np.sqrt(w.latch)*max(m["latch_angle_rad"]-g.latch_tolerance_rad,0.)/g.latch_tolerance_rad,
                np.sqrt(w.relaxation)*m["orientation_relaxation_excess_rad"]/rule.relaxation_scale_rad]
            for i,key in enumerate(["axis","lateral","latch","relaxation"]):
                if key not in rule.active:values[i]=0.
            lo,hi=rule.axial_range_m
            values.extend([max(lo-m["along_axis_m"],0.)/.005,max(m["along_axis_m"]-hi,0.)/.005] if "axial_range" in rule.active else [0.,0.])
            prior=initial if t==0 else poses[t-1]
            previous_along=float((prior[:3,3]-cache.position)@cache.axis)
            progress=rule.direction*(m["along_axis_m"]-previous_along)
            values.append(max(rule.minimum_progress_m-progress,0.)/.005 if "direction" in rule.active else 0.)
            task_parts.append(np.array(values))
        dq=np.diff(np.vstack([self.q0,q]),axis=0)
        d2=np.diff(dq,axis=0)
        return np.concatenate(pose_parts+task_parts+[
            (np.sqrt(cfg.continuity_weight)*dq/cfg.joint_step_scale_rad).ravel(),
            (np.sqrt(cfg.smoothness_weight)*d2/cfg.smoothness_scale_rad).ravel()])

    def sparsity(self):
        mask=lil_matrix((225,50),dtype=int)
        for t in range(10):
            cols=slice(5*t,5*(t+1));mask[6*t:6*t+6,cols]=1
            mask[60+7*t:60+7*t+7,cols]=1
            if t and "direction" in self.schedule.rules[t].active:mask[60+7*t+6,5*(t-1):5*t]=1
            mask[130+5*t:130+5*t+5,cols]=1
            if t:mask[130+5*t:130+5*t+5,5*(t-1):5*t]=1
        for t in range(1,10):
            row=180+5*(t-1)
            mask[row:row+5,5*t:5*(t+1)]=1;mask[row:row+5,5*(t-1):5*t]=1
            if t>1:mask[row:row+5,5*(t-2):5*(t-1)]=1
        return mask.tocsr()


def solve_stage_horizon(ik,targets,q0,schedule,*,config=HorizonIKConfig(objective_mode="task_constrained"),seed=None,prepared=True):
    problem=StageHorizonProblem(ik,targets,q0,schedule,config,prepared=prepared)
    bounds=np.asarray(ik.limits)
    if bounds.shape!=(5,2):raise ValueError("five bounded joints required")
    x0=np.tile(problem.q0,(10,1)) if seed is None else np.asarray(seed,dtype=float)
    if x0.shape!=(10,5) or not np.isfinite(x0).all() or np.any(x0<bounds[:,0]) or np.any(x0>bounds[:,1]):raise ValueError("invalid bounded seed")
    x0=np.clip(x0,bounds[:,0]+1e-10,bounds[:,1]-1e-10)
    started=perf_counter();cpu=process_time()
    result=least_squares(problem.residual,x0.ravel(),bounds=(np.tile(bounds[:,0],10),np.tile(bounds[:,1],10)),
        method="trf",max_nfev=config.max_nfev,jac_sparsity=problem.sparsity() if config.use_jac_sparsity else None)
    q=result.x.reshape(10,5)
    steps=evaluate_stage_path(ik,problem.targets,problem.q0,q,schedule)
    dq=np.diff(np.vstack([problem.q0,q]),axis=0);d2=np.diff(dq,axis=0)
    margin=np.minimum(q-bounds[:,0],bounds[:,1]-q)
    return dict(q_candidate_rad=q.tolist(),steps=steps,strict_complete=bool(result.success and all(s["strict_pose_pass"] for s in steps)),
        task_complete=bool(result.success and all(s["stage_task_pass"] for s in steps)),
        solver_success=bool(result.success),solver_status=int(result.status),solver_message=str(result.message),
        nfev=int(result.nfev),njev=None if result.njev is None else int(result.njev),residual_evaluations=problem.evaluations,
        cost=float(result.cost),elapsed_s=perf_counter()-started,cpu_s=process_time()-cpu,
        joint_margin_min_rad=float(margin.min()),joint_step_max_rad=float(abs(dq).max()),second_difference_max_rad=float(abs(d2).max()),
        config=asdict(config),schedule=schedule.metadata(),prepared_metrics=prepared,
        strict_thresholds=dict(position_m=.005,orientation_rad=.10),
        collision_safety="NOT_CHECKED_BY_OPTIMIZER_requires_separate_interpolation_validation",
        offline_only=True,hardware_validated=False,physical_motion="PHYSICAL_MOTION_NOT_RUN")
