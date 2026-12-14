"""Isolated upstream Pink/Pinocchio differential IK PoC, JSON-lines only.

This driver iterates Pink's public velocity solve and integration APIs per
frozen target. Iteration time is numerical, not a recovered VLA control period.
"""
from hashlib import sha256
import importlib.metadata,json,sys,time
import numpy as np
import pinocchio as pin
import pink
from pink.tasks import FrameTask


def serialize_pose(pose):return np.asarray(pose.homogeneous).tolist()


def main():
    model=None;configuration=None;order=None;mode=None;tip='r3d_tcp';base='base_link'
    for line in sys.stdin:
        try:
            data=json.loads(line);op=data['op']
            if op=='close':print(json.dumps(dict(ok=True,closed=True)),flush=True);break
            if op=='initialize':
                if model is not None:raise ValueError('already initialized')
                xml=data['urdf_xml']
                if sha256(xml.encode()).hexdigest()!=data['urdf_sha256']:raise ValueError('model identity mismatch')
                if data['base_frame']!=base or data['tip_frame']!=tip:raise ValueError('unknown frames')
                full=pin.buildModelFromXML(xml)
                order=data['joint_order'];keep=set(order)
                if keep!=set(['joint1','joint2','joint3','joint4','joint5']):raise ValueError('wrong arm joints')
                locked=[i for i in range(1,full.njoints) if full.names[i] not in keep]
                model=pin.buildReducedModel(full,locked,pin.neutral(full))
                if model.nq!=5 or model.nv!=5 or list(model.names)[1:]!=order:raise ValueError('reduced model order mismatch')
                tip_id=model.getFrameId(tip);base_id=model.getFrameId(base)
                if tip_id>=model.nframes or base_id>=model.nframes:raise ValueError('missing frame')
                mode=data['mode']
                if mode not in ['full_pose','position_only']:raise ValueError('task constraints not implemented')
                timeout=float(data['timeout_s']);maximum=min(int(data['max_iterations']),80)
                if not 0<timeout<=2 or maximum<1:raise ValueError('invalid budget')
                limits=np.column_stack([model.lowerPositionLimit,model.upperPositionLimit])
                task=FrameTask(tip,position_cost=200.,orientation_cost=10. if mode=='full_pose' else 0.,gain=.5,lm_damping=1e-6)
                print(json.dumps(dict(ok=True,urdf_sha256=data['urdf_sha256'],joint_order=order,limits=limits.tolist(),solver='pink',mode=mode,
                    versions={n:importlib.metadata.version(n) for n in ['pin-pink','pin','qpsolvers','quadprog','numpy','scipy','cmeel-urdfdom','cmeel-tinyxml2']},
                    reduction='full URDF fixed base; off-arm joints locked at neutral; all five original arm joints retained',
                    dt=.05,dt_semantics='NUMERICAL_INTEGRATION_ONLY_NOT_TRAINING_ACTION_INTERVAL',position_cost=200.,orientation_cost=10. if mode=='full_pose' else 0.,
                    gain=.5,lm_damping=1e-6,maximum_integrations=maximum,qp_solver='quadprog',native_whole_pose_termination='NOT_PROVIDED_BY_DIFFERENTIAL_API',offline_only=True)),flush=True)
                continue
            if op!='solve' or model is None:raise ValueError('not initialized')
            seed=np.array(data['seed'],dtype=float);target=np.array(data['target'],dtype=float)
            if seed.shape!=(5,) or not np.isfinite(seed).all() or np.any(seed<limits[:,0]) or np.any(seed>limits[:,1]):raise ValueError('invalid seed')
            if target.shape!=(4,4) or not np.isfinite(target).all() or not np.allclose(target[3],[0,0,0,1]) or not np.allclose(target[:3,:3].T@target[:3,:3],np.eye(3),atol=1e-7):raise ValueError('invalid target')
            started=time.perf_counter();cpu=time.process_time();calls=0;status='ITERATION_BUDGET_EXHAUSTED';error=None;success=False
            configuration=pink.Configuration(model,model.createData(),seed)
            world_base=configuration.get_transform_frame_to_world(base)
            goal=world_base*pin.SE3(target[:3,:3],target[:3,3]);task.set_target(goal)
            for iteration in range(maximum+1):
                actual=configuration.get_transform_frame_to_world(tip)
                p=float(np.linalg.norm(actual.translation-goal.translation));r=float(np.linalg.norm(pin.log3(goal.rotation@actual.rotation.T)))
                if p<=1e-5 and (mode=='position_only' or r<=1e-5):success=True;status='DRIVER_GEOMETRIC_CONVERGENCE';break
                if time.perf_counter()-started>=timeout:status='DRIVER_WALL_BUDGET_EXHAUSTED';break
                if iteration==maximum:break
                try:
                    velocity=pink.solve_ik(configuration,[task],.05,solver='quadprog',safety_break=True)
                    configuration.integrate_inplace(velocity,.05);calls+=1
                except Exception as exc:status='UPSTREAM_EXCEPTION';error=dict(type=type(exc).__name__,message=str(exc));break
            actual_base=configuration.get_transform_frame_to_world(base).inverse()*configuration.get_transform_frame_to_world(tip)
            print(json.dumps(dict(ok=True,q=configuration.q.tolist(),success=success,native_code=None,native_failure=error,
                driver_status=status,native_qp_status='velocity returned or exception; public solve_ik does not expose QP result code',
                candidate_source='PINK_INTEGRATED_CONFIGURATION',iterations=calls,wall_s=time.perf_counter()-started,cpu_s=time.process_time()-cpu,
                native_fk=serialize_pose(actual_base)),allow_nan=False),flush=True)
        except Exception as exc:print(json.dumps(dict(ok=False,error=type(exc).__name__+': '+str(exc))),flush=True)


if __name__=='__main__':main()
