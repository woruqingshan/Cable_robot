"""R3-C independent stage acceptance and real FCL counterexamples."""
from dataclasses import replace
import importlib.util,json,os,sys
from pathlib import Path
import numpy as np
import pytest
from scipy.spatial.transform import Rotation
from test_r2_retargeting import solver as synthetic_solver
from workspace_analysis.retargeting.task_constraints import TaskGeometry,measure_task
from workspace_analysis.retargeting.stage_constraints import load_schedule,StageSchedule,PreparedTaskMetrics,evaluate_stage_path
from workspace_analysis.retargeting.stage_ik import solve_stage_horizon,StageHorizonProblem
from workspace_analysis.retargeting.horizon_ik import HorizonIKConfig,solve_horizon
ROOT=Path(__file__).resolve().parents[1]


def fixture():
    ik=synthetic_solver();geometry=TaskGeometry(T_base_port=np.eye(4));schedule=load_schedule(geometry)
    offsets=[-.04,-.03,-.02,-.01,0.,.006,.012,.004,-.02,-.04]
    lateral=[.03,.015,.008,.003,0,0,0,0,0,0]
    goals=[]
    for x,z in zip(lateral,offsets):
        t=np.eye(4);t[:3,3]=[x,0,z];goals.append(t)
    return ik,geometry,schedule,goals,np.array([.03,0,-.04,0,0])


def test_cached_task_metrics_match_independent_baseline():
    rng=np.random.default_rng(20261213)
    for _ in range(30):
        port=np.eye(4);port[:3,:3]=Rotation.random(random_state=rng).as_matrix();port[:3,3]=rng.uniform(-.1,.1,3)
        g=TaskGeometry(T_base_port=port);prepared=PreparedTaskMetrics(g)
        actual=np.eye(4);actual[:3,:3]=Rotation.random(random_state=rng).as_matrix();actual[:3,3]=rng.uniform(-.1,.1,3)
        target=np.eye(4);target[:3,:3]=Rotation.random(random_state=rng).as_matrix()
        a=measure_task(actual,target,g);b=prepared.measure(actual,target)
        for k in a:
            if isinstance(a[k],(float,list)) and k not in ['violations']:np.testing.assert_allclose(a[k],b[k],atol=1e-12,rtol=0)
            else:assert a[k]==b[k]


def test_free_approach_stage_acceptance_keeps_frozen_goals():
    ik,g,s,goals,q0=fixture();before=np.array(goals,copy=True)
    result=solve_stage_horizon(ik,goals,q0,s)
    assert result['solver_success'] and result['strict_complete'] and result['task_complete']
    fixed=solve_horizon(ik,goals,q0,config=HorizonIKConfig(objective_mode='task_constrained'),task_geometry=g)
    assert not fixed['task_complete']
    np.testing.assert_array_equal(goals,before)
    assert result['collision_safety'].startswith('NOT_CHECKED')


def test_signed_progress_rejects_strict_pose_compatible_backwards_insertion():
    ik,g,s,goals,q0=fixture()
    q=np.array([[t[0,3],0,t[2,3],0,0] for t in goals]);q[5,2]=.010;q[6,2]=.008
    steps=evaluate_stage_path(ik,goals,q0,q,s)
    assert steps[6]['strict_pose_pass']
    assert 'STAGE_DIRECTION_EXCEEDED' in steps[6]['stage_violations']
    assert not steps[6]['stage_task_pass']


def test_prepared_and_uncached_residuals_and_sparse_dependencies_match():
    ik,g,s,goals,q0=fixture();cfg=HorizonIKConfig(objective_mode='task_constrained')
    a=StageHorizonProblem(ik,goals,q0,s,cfg);b=StageHorizonProblem(ik,goals,q0,s,cfg,prepared=False)
    rng=np.random.default_rng(42);x=rng.uniform(-.10,.10,50)
    np.testing.assert_allclose(a.residual(x),b.residual(x),atol=1e-11,rtol=0)
    sparse=a.sparsity().toarray();baseline=a.residual(x)
    for i in range(50):
        y=x.copy();y[i]+=1e-7;derivative=(a.residual(y)-baseline)/1e-7
        assert np.max(np.abs(derivative[sparse[:,i]==0]),initial=0.)<1e-5
    fast=solve_stage_horizon(ik,goals,q0,s)
    slow=solve_stage_horizon(ik,goals,q0,s,prepared=False)
    np.testing.assert_allclose(fast['q_candidate_rad'],slow['q_candidate_rad'],atol=1e-5,rtol=0)
    assert (fast['strict_complete'],fast['task_complete'])==(slow['strict_complete'],slow['task_complete'])


def test_invalid_schedule_and_budget_exhaustion_cannot_pass():
    ik,g,s,goals,q0=fixture()
    with pytest.raises(ValueError):StageSchedule(tuple(reversed(s.labels)),tuple(reversed(s.rules)))
    with pytest.raises(ValueError):StageSchedule(s.labels[:-1],s.rules[:-1])
    with pytest.raises(ValueError):StageSchedule(s.labels,s.rules,source='PREDICTED_BY_VLA')
    r=solve_stage_horizon(ik,goals,q0,s,config=HorizonIKConfig(objective_mode='task_constrained',max_nfev=1))
    assert not r['solver_success'] and not r['task_complete']
    assert r['joint_margin_min_rad']>=0


def test_collision_gate_is_independent_of_stage_objective():
    ik,g,s,goals,q0=fixture();ik.collision_check=lambda q,t:False
    result=solve_stage_horizon(ik,goals,q0,s)
    assert not result['task_complete']
    assert all('COLLISION_REJECTED' in x['stage_violations'] for x in result['steps'])


def test_fixed_review_rejects_moving_mount_and_preserves_geometry():
    from workspace_analysis.robot.model import load_model,model_from_xml
    from workspace_analysis.collision.fixed_assembly_review import fixed_assembly_semantic
    from workspace_analysis.collision.errors import CollisionError
    import xml.etree.ElementTree as ET
    model=load_model(ROOT/'config/workspace.yaml');semantic=fixed_assembly_semantic(model)
    pairs=semantic.wire()['semantic']['disabled_pairs'];assert len(pairs)==5
    tree=ET.fromstring(model.urdf_xml)
    joint=next(x for x in tree.findall('joint') if x.get('name')=='gripper_joint')
    joint.set('type','revolute')
    for element in list(joint):
        if element.tag in ['axis','limit']:joint.remove(element)
    ET.SubElement(joint,'axis',xyz='0 0 1');ET.SubElement(joint,'limit',lower='-1',upper='1',effort='1',velocity='1')
    changed=model_from_xml(ET.tostring(tree,encoding='unicode'),source_hashes=model.source_hashes)
    with pytest.raises(CollisionError,match='Moving'):fixed_assembly_semantic(changed)
    sys.path.insert(0,str(ROOT/'experiments'))
    from r3c_common import augment_synthetic_tool
    cfg=json.loads((ROOT/'config/r3c_stages.json').read_text())
    tool,T,meta=augment_synthetic_tool(model,cfg)
    assert meta['original_vendor_elements_unchanged'] and T[2,3]==.03
    assert len(fixed_assembly_semantic(tool).wire()['semantic']['disabled_pairs'])==5


def test_native_fixed_acm_keeps_all_environment_and_moving_contacts(tmp_path):
    from workspace_analysis.robot.model import load_model
    from workspace_analysis.robot.fk import ForwardKinematics
    from workspace_analysis.collision.fixed_assembly_review import fixed_assembly_semantic
    from workspace_analysis.collision.client import CollisionClient
    sys.path.insert(0,str(ROOT/'experiments'));from inspect_r3b_simulation import make_scene
    model=load_model(ROOT/'config/workspace.yaml');fk=ForwardKinematics(model)
    scene=make_scene(fk([0.,-.4,1.2,.7707963268,0.]),tmp_path/'scene.yaml')
    sem=fixed_assembly_semantic(model)
    with CollisionClient(os.environ['C1_BACKEND']) as c:
        c.initialize(model,scene,semantic=sem)
        r=c.query(model,[0.]*5)
        raw={tuple(sorted([p['first'],p['second']])) for p in r['colliding_pairs'] if p['kind']=='self'}
        blocked={tuple(p) for p in r['semantic_blocking_pairs']}
        exempt={tuple(p) for p in sem.wire()['semantic']['disabled_pairs']}
        assert raw&exempt
        assert blocked==raw-exempt
        assert r['semantic_clearance']['environment']==r['clearance']['environment']
        assert r['semantic_self_collision'] and not r['hardware_validated']


def test_native_environment_interpolation_and_nonadjacent_self_counterexamples(tmp_path):
    from workspace_analysis.robot.model import model_from_xml
    from workspace_analysis.collision.client import CollisionClient
    from workspace_analysis.scene.schema import load_scene
    import yaml
    sys.path.insert(0,str(ROOT/'experiments'));from inspect_r3b_simulation import make_scene
    port=np.eye(4);port[0,3]=10
    make_scene(port,tmp_path/'far.yaml');data=yaml.safe_load((tmp_path/'far.yaml').read_text())
    data['scene']['collision_objects'].append(dict(id='midpoint_obstacle',type='box',parent_frame='base_link',
        pose=dict(position_m=[.2,0,.2],quaternion_xyzw=[0,0,0,1]),size_m=[.03,.03,.03]))
    (tmp_path/'obstacle.yaml').write_text(yaml.safe_dump(data));scene=load_scene(tmp_path/'obstacle.yaml')
    xml='<robot name="fixture"><link name="base_link"/><link name="rotor"/><link name="end_effector_link"><collision><geometry><box size=".02 .02 .02"/></geometry></collision></link><joint name="j" type="revolute"><parent link="base_link"/><child link="rotor"/><axis xyz="0 0 1"/><limit lower="-1.5" upper="1.5" effort="1" velocity="1"/></joint><joint name="tip" type="fixed"><parent link="rotor"/><child link="end_effector_link"/><origin xyz=".2 0 .2"/></joint></robot>'
    model=model_from_xml(xml,joint_order=['j'])
    with CollisionClient(os.environ['C1_BACKEND']) as c:
        c.initialize(model,scene)
        ends=[c.query(model,[q]) for q in [-1.,1.]]
        assert all(not r['environment_collision'] and not r['self_collision'] for r in ends)
        middle=c.query(model,[0.]);assert middle['environment_collision']
        assert all(not c.query(model,[q])['environment_collision'] for q in np.linspace(-1.2,-.8,21))
    self_xml=xml.replace('</robot>','<link name="fixed_block"><collision><geometry><box size=".03 .03 .03"/></geometry></collision></link><joint name="block" type="fixed"><parent link="base_link"/><child link="fixed_block"/><origin xyz=".2 0 .2"/></joint></robot>')
    model=model_from_xml(self_xml,joint_order=['j']);far=load_scene(tmp_path/'far.yaml')
    with CollisionClient(os.environ['C1_BACKEND']) as c:
        c.initialize(model,far)
        assert c.query(model,[0.])['self_collision']
        assert not c.query(model,[1.])['self_collision']


def test_native_folded_vendor_nonadjacent_collision_stays_blocking(tmp_path):
    from workspace_analysis.robot.model import load_model
    from workspace_analysis.collision.fixed_assembly_review import fixed_assembly_semantic
    from workspace_analysis.collision.client import CollisionClient
    sys.path.insert(0,str(ROOT/'experiments'));from inspect_r3b_simulation import make_scene
    model=load_model(ROOT/'config/workspace.yaml');port=np.eye(4);port[0,3]=10
    scene=make_scene(port,tmp_path/'far.yaml')
    q=[-.4011065944589485,-.7532392525972711,-2.0163139723699257,.2322389345037803,-1.6330168755104204]
    pair=('back_shell_black_link','gripper_link')
    with CollisionClient(os.environ['C1_BACKEND']) as c:
        c.initialize(model,scene,semantic=fixed_assembly_semantic(model))
        folded=c.query(model,q);normal=c.query(model,[0.,-.4,1.2,.7707963268,0.])
        assert list(pair) in folded['semantic_blocking_pairs']
        assert list(pair) not in normal['semantic_blocking_pairs']
        assert not folded['environment_collision']


def test_relaxation_ablation_keeps_residual_scale_fixed():
    ik,g,s,goals,q0=fixture()
    no_relax=load_schedule(g,relaxation=1e-9)
    assert all(a.relaxation_scale_rad==b.relaxation_scale_rad==.30 for a,b in zip(s.rules,no_relax.rules))
    rotated=[np.array(t,copy=True) for t in goals]
    for t in rotated:t[:3,:3]=Rotation.from_euler('z',.25).as_matrix()
    x=np.tile(q0,(10,1)).ravel()
    problem=StageHorizonProblem(ik,rotated,q0,no_relax,HorizonIKConfig(objective_mode='task_constrained'))
    value=problem.residual(x)[60+7*4+3]
    assert abs(value-np.sqrt(.2)*(.25-1e-9)/.30)<1e-10
