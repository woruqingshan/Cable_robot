"""Explicit synthetic stage schedules and independent component acceptance.

The saved VLA references are immutable inputs. Stages are supplied by the
experiment, never inferred as policy understanding. No execution timing exists.
"""
from dataclasses import dataclass,asdict,replace
from pathlib import Path
import json
import numpy as np
from scipy.spatial.transform import Rotation
from ..geometry.se3 import validate_transform
from .task_constraints import TaskGeometry,TaskWeights,measure_task

STAGES=("Approach","Pre-insertion","Alignment","Insertion","Retraction")
COMPONENTS=("axis","lateral","latch","relaxation","axial_range","direction")
DEFAULT_CONFIG=Path(__file__).resolve().parents[3]/"config/r3c_stages.json"


@dataclass(frozen=True)
class StageRule:
    name:str
    active:tuple
    geometry:TaskGeometry
    axial_range_m:tuple
    direction:int=0
    minimum_progress_m:float=0.
    weights:TaskWeights=TaskWeights()
    relaxation_scale_rad:float=.30

    def __post_init__(self):
        if not np.isfinite(self.relaxation_scale_rad) or self.relaxation_scale_rad<=0:raise ValueError("invalid relaxation residual scale")
        if self.name not in STAGES or len(set(self.active))!=len(self.active) or not set(self.active)<=set(COMPONENTS):
            raise ValueError("invalid explicit stage/active constraint set")
        if len(self.axial_range_m)!=2 or not np.isfinite(self.axial_range_m).all() or self.axial_range_m[0]>self.axial_range_m[1]:
            raise ValueError("invalid axial interval")
        if self.direction not in (-1,0,1) or not np.isfinite(self.minimum_progress_m) or self.minimum_progress_m<0:
            raise ValueError("invalid signed progress")
        if "direction" in self.active and not self.direction:raise ValueError("direction constraint needs a sign")


@dataclass(frozen=True)
class StageSchedule:
    labels:tuple
    rules:tuple
    source:str="SYNTHETIC_EXPLICIT_SCHEDULE"

    def __post_init__(self):
        if self.source!="SYNTHETIC_EXPLICIT_SCHEDULE" or len(self.labels)!=10 or len(self.rules)!=10:
            raise ValueError("ten explicit synthetic stages required")
        if set(self.labels)!=set(STAGES):raise ValueError("all five stages required")
        order=[STAGES.index(s) for s in self.labels]
        if order!=sorted(order) or any(r.name!=s for r,s in zip(self.rules,self.labels)):
            raise ValueError("nonmonotonic/inconsistent stage schedule")

    def metadata(self):
        return dict(source=self.source,labels=list(self.labels),rules=[asdict(r) for r in self.rules])


def load_schedule(geometry,config_path=DEFAULT_CONFIG,*,relaxation=None):
    cfg=json.loads(Path(config_path).read_text())
    if cfg["calibration_status"]!="SYNTHETIC_UNCALIBRATED":raise ValueError("unverified geometry cannot be relabelled")
    rules=[]
    for label in cfg["labels"]:
        d=cfg["rules"][label]
        g=replace(geometry,lateral_tolerance_m=d["lateral_m"],axis_tolerance_rad=d["axis_rad"],
                  latch_tolerance_rad=d["latch_rad"],orientation_relaxation_rad=max(1e-9,d["relaxation_rad"] if relaxation is None else relaxation))
        rules.append(StageRule(label,tuple(d["active"]),g,tuple(d["axial_range_m"]),d["direction"],d["minimum_progress_m"],TaskWeights(**d["weights"])))
    return StageSchedule(tuple(cfg["labels"]),tuple(rules))


class PreparedTaskMetrics:
    """Validated invariants cached once; numeric equivalence checked against measure_task.

    Solver poses/targets must already have passed validate_transform at the API
    boundary. This does not replace the independent post-solve validator.
    """
    def __init__(self,geometry):
        self.geometry=geometry
        port=validate_transform(geometry.T_base_port)
        self.position=port[:3,3].copy()
        self.axis=port[:3,:3]@np.array(geometry.port_axis_port)
        self.latch=port[:3,:3]@np.array(geometry.port_latch_port)
        self.tool_axis=np.array(geometry.tool_axis_tcp)
        self.tool_latch=np.array(geometry.tool_latch_tcp)

    def measure(self,pose,target,rotvec=None):
        axis=self.axis;g=self.geometry
        tool_axis=pose[:3,:3]@self.tool_axis
        feature=pose[:3,:3]@self.tool_latch
        angle=float(np.arctan2(np.linalg.norm(np.cross(axis,tool_axis)),np.dot(axis,tool_axis)))
        offset=pose[:3,3]-self.position;along=float(offset@axis)
        lateral_vector=offset-along*axis;lateral=float(np.linalg.norm(lateral_vector))
        projected=feature-float(feature@axis)*axis;norm=np.linalg.norm(projected)
        latch=np.pi if norm<=1e-9 else abs(float(np.arctan2(axis@np.cross(self.latch,projected/norm),self.latch@(projected/norm))))
        rv=Rotation.from_matrix(target[:3,:3]@pose[:3,:3].T).as_rotvec() if rotvec is None else rotvec
        axial=abs(float(rv@axis));excess=max(axial-g.orientation_relaxation_rad,0.)
        violations=[]
        if angle>g.axis_tolerance_rad:violations.append("TASK_AXIS_EXCEEDED")
        if lateral>g.lateral_tolerance_m:violations.append("TASK_LATERAL_EXCEEDED")
        if latch>g.latch_tolerance_rad:violations.append("TASK_LATCH_EXCEEDED")
        if excess>1e-6:violations.append("BOUNDED_ORIENTATION_RELAXATION_EXCEEDED")
        return dict(axis_angle_rad=angle,lateral_error_m=lateral,lateral_error_vector_m=lateral_vector.tolist(),
            along_axis_m=along,latch_angle_rad=latch,axial_orientation_error_rad=axial,
            orientation_relaxation_excess_rad=excess,task_constraints_pass=not violations,violations=violations,geometry_source="SYNTHETIC")


def stage_violations(metrics,rule,previous_along,position_error):
    # Acceptance is independent of optimizer residual weights.
    checks={"axis":metrics["axis_angle_rad"]>rule.geometry.axis_tolerance_rad,
            "lateral":metrics["lateral_error_m"]>rule.geometry.lateral_tolerance_m,
            "latch":metrics["latch_angle_rad"]>rule.geometry.latch_tolerance_rad,
            "relaxation":metrics["orientation_relaxation_excess_rad"]>1e-6,
            "axial_range":not rule.axial_range_m[0]-1e-6<=metrics["along_axis_m"]<=rule.axial_range_m[1]+1e-6,
            "direction":rule.direction*(metrics["along_axis_m"]-previous_along)<rule.minimum_progress_m-1e-6}
    violations=["STAGE_"+key.upper()+"_EXCEEDED" for key in rule.active if checks[key]]
    if position_error>.005:violations.append("POSITION_RESIDUAL_EXCEEDED")
    return violations


def evaluate_stage_path(ik,targets,q0,q,schedule):
    """Use original measure_task, not the optimizer cache, for final acceptance."""
    q0=ik.model.validate_q(q0);previous=ik.tcp(q0);steps=[]
    for index,(angles,target,rule) in enumerate(zip(q,targets,schedule.rules)):
        actual=ik.tcp(ik.model.validate_q(angles));goal=validate_transform(target)
        p=float(np.linalg.norm(actual[:3,3]-goal[:3,3]));r=float(Rotation.from_matrix(goal[:3,:3]@actual[:3,:3].T).magnitude())
        metrics=measure_task(actual,goal,rule.geometry)
        port=validate_transform(rule.geometry.T_base_port);axis=port[:3,:3]@np.array(rule.geometry.port_axis_port)
        prior=float((previous[:3,3]-port[:3,3])@axis)
        violations=stage_violations(metrics,rule,prior,p)
        if ik.workspace_check is not None and not ik.workspace_check(angles,actual):violations.append("WORKSPACE_REJECTED")
        if ik.collision_check is not None and not ik.collision_check(angles,actual):violations.append("COLLISION_REJECTED")
        steps.append(dict(index=index,phase=rule.name,q_rad=np.asarray(angles).tolist(),fk_T_base_tcp=actual.tolist(),
            position_m=p,orientation_rad=r,strict_pose_pass=p<=.005 and r<=.10,stage_task_pass=not violations,
            stage_violations=violations,task=metrics,previous_along_m=prior,
            signed_axial_progress_m=rule.direction*(metrics["along_axis_m"]-prior),active=list(rule.active)))
        previous=actual
    if len(steps)!=10:raise ValueError("complete ten-step evaluation required")
    return steps
