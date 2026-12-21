"""Runtime trajectories. Reference and measured states are always separate."""
import numpy as np
from deployment.local.phase16g4_supervision import POLICY
from scipy.spatial.transform import Rotation
from deployment.local.phase1_adapter import NAMES, URDF
from deployment.local.phase1_supervised import require
from workspace_analysis.retargeting.source_action import interpret_chunk, source_goal
from workspace_analysis.retargeting.pipeline import retarget_offline, target_goal


def pose_error(goal, actual):
    return [float(np.linalg.norm(goal[:3,3]-actual[:3,3])),
            float(Rotation.from_matrix(goal[:3,:3]@actual[:3,:3].T).magnitude())]


def distances(points):
    xyz=np.asarray(points)
    return dict(length_m=float(np.linalg.norm(np.diff(xyz,axis=0),axis=1).sum()),
                net_m=float(np.linalg.norm(xyz[-1]-xyz[0])))


def strict(errors):
    return bool(errors[0]<=.005 and errors[1]<=.10)


class Trajectory:
    def __init__(self, adapter, ik, rate):
        self.a,self.ik=adapter,ik
        require(np.isfinite(rate) and rate>0,"invalid command speed")
        self.rate=rate

    def q(self,p):
        return self.a.decode([p[:5]])[0]

    def fk(self,p):
        return self.ik.tcp(self.q(p))

    def solve(self,p,goal):
        q0=self.q(p)
        sol=self.ik.solve(goal,q0)
        require(sol.accepted,sol.failure_reason or "IK rejected")
        pulse=self.a.encode([sol.q_rad],names=NAMES,units="absolute_rad",model_sha=URDF)[0]
        actual=self.fk(pulse)
        residual=pose_error(goal,actual)
        require(strict(residual),"quantized pose residual")
        travel=max(abs(pulse-p[:5]))
        duration=max(.8,float(travel)/self.rate)
        require(.02<=duration<=30,"vendor duration outside range")
        return dict(start=p.tolist(),q0_rad=q0.tolist(),fk0=self.ik.tcp(q0).tolist(),
                    goal=goal.tolist(),target_rad=list(sol.q_rad),pulse=pulse.tolist(),
                    duration_s=duration,urdf=URDF,ik_error=[sol.position_residual_m,sol.orientation_residual_rad],
                    rounded_error=residual,rounded_fk=actual.tolist(),
                    margin_rad=float(np.min(np.minimum(self.q(pulse)-self.a.limits[:,0],
                                                       self.a.limits[:,1]-self.q(pulse)))))

    def vla_goal(self,p,delta,prior):
        current=self.fk(p)
        src=source_goal(current,delta,previous_goal_orientation=prior)
        return target_goal(current,src,current,mode="source_faithful",T_target_base_source_base=np.eye(4))

    def preview(self,start,*,witness=None,action=None):
        require((witness is None)!=(action is None),"one trajectory source")
        p=start.copy()
        rows=[]
        rejection=None
        prior=None
        xyz=[self.fk(start)[:3,3]]
        deltas=interpret_chunk(action).deltas if action is not None else None
        for i,step in enumerate(deltas if action is not None else witness):
            try:
                goal=self.ik.tcp(step) if witness is not None else self.vla_goal(p,step,prior)
                row=self.solve(p,goal)
            except ValueError as exc:
                rejection=dict(index=i,reason=str(exc))
                break
            if witness is not None:
                row["witness_rad"]=list(step)
            else:
                row["native"]=action["values"][i]
            prior=goal[:3,:3]
            rows.append(row)
            p[:5]=row["pulse"]
            xyz.append(self.fk(p)[:3,3])
        path=np.array([start[:5].tolist()]+[r["pulse"] for r in rows])
        result=dict(steps=rows,strict_quantized_prefix=len(rows),first_failure=rejection,
                    min_margin_rad=min((r["margin_rad"] for r in rows),default=None),
                    range_pulse=np.stack((path.min(0),path.max(0)),axis=1).tolist(),
                    travel_pulse=np.abs(np.diff(path,axis=0)).sum(0).tolist(),
                    duration_s=sum(r["duration_s"] for r in rows),**distances(xyz))
        if action is not None:
            legacy=retarget_offline(action,self.ik,self.q(start),self.fk(start),np.eye(4),mode="source_faithful")
            result["offline_r2"]=dict(completed=legacy["completed_steps"],failure=legacy["first_failure_index"],
                q_rad=[s["ik"]["q_rad"] for s in legacy["steps"]],targets=[s["target_goal_T"] for s in legacy["steps"]])
        return result


def inside(x,limits):
    return bool(np.all(x>=limits[:,0]) and np.all(x<=limits[:,1]))


def review_path(traj,p,target,region):
    box=np.array(region["xyz_mm"])
    joints=np.array(region["arm_pulse"])
    require(box.shape==(3,2) and joints.shape==(5,2) and np.isfinite(box).all() and
            np.isfinite(joints).all(),"invalid reviewed area")
    n=int(max(abs(np.array(target)-p[:5])))
    for value in np.rint(np.linspace(p[:5],target,n+1)).astype(int):
        require(inside(value,joints),"outside reviewed joints")
        require(inside(traj.fk(value)[:3,3]*1000,box),"outside reviewed workspace")


def classify(target,p,initial,errors):
    """Called only after stationary fresh readings. Retain both independent verdicts."""
    e=np.abs(target-p[:5])
    delta=target-initial[:5]
    k=int(np.argmax(abs(delta)))
    moved=(p[k]-initial[k])*np.sign(delta[k])
    joint=bool(max(e)<=POLICY.track)
    task=strict(errors)
    fault=(max(e)>POLICY.path_pulse or errors[0]>POLICY.endpoint_m or errors[1]>POLICY.endpoint_rad or
           (abs(delta[k])>=POLICY.stall_delta and moved<POLICY.stall_progress))
    state=("FAILED" if fault else "JOINT_REACHED" if joint else
           "TASK_SPACE_ACCEPTED" if task else "STABLE_WITH_RESIDUAL")
    return dict(state=state,joint_reached=joint and not fault,task_space_accepted=task and not fault,
                measured_error_m_rad=errors,dominant_progress_pulse=int(moved))
