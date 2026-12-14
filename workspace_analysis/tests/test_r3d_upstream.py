"""Independent contract checks and actual upstream IK/FK regression controls."""
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace
import json,os
import numpy as np
import pytest
from scipy.spatial.transform import Rotation
from workspace_analysis.retargeting.external_ik import ExternalIKClient,ExternalIKError,tcp_description
from workspace_analysis.retargeting.ik_comparison import IKSequenceRequest,compare_method
from workspace_analysis.retargeting.stage_constraints import load_schedule
from workspace_analysis.retargeting.task_constraints import TaskGeometry
from test_r2_retargeting import solver as synthetic_solver


def synthetic_request():
    ik=synthetic_solver();ik.model.metadata=lambda:dict(expanded_urdf_sha256='synthetic_only')
    goals=[]
    for z in [-.04,-.03,-.02,-.01,0,.006,.012,.004,-.02,-.04]:
        t=np.eye(4);t[2,3]=z;goals.append(tuple(map(tuple,t)))
    request=IKSequenceRequest('synthetic_only',(0,0,-.04,0,0),tuple(goals),tuple(map(tuple,np.eye(4))),tuple(map(tuple,ik.limits)),
        'base_link','r3d_tcp',load_schedule(TaskGeometry(T_base_port=np.eye(4))),'KNOWN_FEASIBLE_SYNTHETIC_REFERENCE','EXPLICIT_SYNTHETIC_Q0')
    return ik,request


def test_request_identity_frames_limits_and_counterfactual_provenance():
    ik,r=synthetic_request();targets=r.validated(ik.model)
    assert not targets.flags.writeable
    for changed in [replace(r,model_sha256='wrong'),replace(r,source_frame='unresolved_camera'),replace(r,joint_limits=tuple([(-1.,1.)]*5)),
                    replace(r,targets=r.targets[:-1]),replace(r,input_source='REAL_VLA_ACTION_COUNTERFACTUAL_Q0',q0_provenance='MATCHED_REAL_FEEDBACK')]:
        with pytest.raises(ValueError):changed.validated(ik.model)


def test_unsupported_native_task_mode_is_rejected_before_process_start(tmp_path):
    with pytest.raises(ValueError,match='NOT_SUPPORTED'):
        ExternalIKClient(None,np.eye(4),solver='moveit_kdl',mode='task_constrained',backend='/missing',runtime_prefix='/missing',output_dir=tmp_path)


def test_native_failure_does_not_become_geometric_success(monkeypatch):
    import workspace_analysis.retargeting.ik_comparison as module
    ik,r=synthetic_request();monkeypatch.setattr(module,'ReferencePoseIK',lambda *a,**kw:ik)
    client=SimpleNamespace(model=ik.model,ik=ik,identity=dict(timeout_s=.05,max_iterations=50))
    client.solve=lambda goal,previous:dict(q=[0,0,goal[2,3],0,0],success=False,native_code=-31,wall_s=.001,cpu_s=.001)
    result=compare_method(ik.model,r,'synthetic_native',client=client)
    assert result['strict_geometric_complete'] and result['task_geometric_complete']
    assert not result['strict_complete'] and not result['task_complete'] and not result['solver_accepted']
    assert all(s['native_code']==-31 for s in result['native'])


def test_position_only_success_does_not_imply_task_or_pose_success(monkeypatch):
    import workspace_analysis.retargeting.ik_comparison as module
    ik,r=synthetic_request();monkeypatch.setattr(module,'ReferencePoseIK',lambda *a,**kw:ik)
    client=SimpleNamespace(model=ik.model,ik=ik,identity=dict(timeout_s=.05,max_iterations=50))
    client.solve=lambda goal,previous:dict(q=[0,0,goal[2,3],.16,0],success=True,native_code=1,wall_s=.001,cpu_s=.001)
    result=compare_method(ik.model,r,'synthetic_position_only',client=client)
    assert result['position_only_complete'] and not result['strict_complete'] and not result['task_complete']


def test_independent_fk_mismatch_fails_closed():
    ik,r=synthetic_request();client=ExternalIKClient.__new__(ExternalIKClient);client.ik=ik;client.model=ik.model
    incorrect=ik.tcp(r.q0);incorrect[0,3]+=.01
    client._call=lambda request:dict(q=list(r.q0),native_fk=incorrect.tolist(),success=True)
    with pytest.raises(ExternalIKError,match='FK mismatch'):client.solve(ik.tcp(r.q0),r.q0)


def test_tcp_attachment_does_not_mutate_original_urdf():
    import xml.etree.ElementTree as ET
    m=SimpleNamespace(urdf_xml='<robot name="fixture"><link name="base_link"/><link name="end_effector_link"/></robot>',ee_frame='end_effector_link',base_frame='base_link')
    original=m.urdf_xml;tool=np.eye(4);tool[:3,3]=[.01,-.02,.03];tool[:3,:3]=Rotation.from_euler('xyz',[.2,-.1,.3]).as_matrix()
    xml,srdf=tcp_description(m,tool)
    assert m.urdf_xml==original
    assert [ET.tostring(x) for x in ET.fromstring(xml)][:-2]==[ET.tostring(x) for x in ET.fromstring(original)]
    assert 'r3d_tcp' in srdf


def real_client(tmp_path,solver,mode='full_pose',tool=None):
    from workspace_analysis.robot.model import load_model
    root=Path(__file__).resolve().parents[1];model=load_model(root/'config/workspace.yaml')
    tool=np.eye(4) if tool is None else tool
    required=['R3D_BACKEND','R3D_TRAC_PREFIX']+(['R3D_PINK_PYTHON'] if solver=='pink' else [])
    for key in required:
        if key not in os.environ:pytest.fail('BLOCKED_MISSING_UPSTREAM_RUNTIME '+key)
    return ExternalIKClient(model,tool,solver=solver,mode=mode,backend=os.environ['R3D_BACKEND'],runtime_prefix=os.environ['R3D_TRAC_PREFIX'],
        output_dir=tmp_path,timeout_s=.05,max_iterations=500,pink_python=os.environ.get('R3D_PINK_PYTHON'),pink_worker=root/'experiments/pink_r3d_worker.py')


@pytest.mark.parametrize('solver',['moveit_kdl','trac_ik','pink'])
def test_actual_upstream_known_fk_and_nonidentity_tcp(tmp_path,solver):
    tool=np.eye(4);tool[:3,3]=[.005,-.003,.03];tool[:3,:3]=Rotation.from_euler('xyz',[.1,-.2,.15]).as_matrix()
    with real_client(tmp_path,solver,tool=tool) as client:
        anchor=np.array([0,-.4,1.2,.7707963267948966,0]);rng=np.random.default_rng(20261214)
        for q in [anchor]+[anchor+rng.uniform(-.15,.15,5) for _ in range(8)]:
            out=client.solve(client.ik.tcp(q),q)
            assert out['success'] and out['position_error_m']<1e-7 and out['orientation_error_rad']<1e-7
            assert out['native_pykdl_fk_max_difference']<1e-9
        nearby=anchor+np.array([.01,-.02,.03,-.01,.02]);out=client.solve(client.ik.tcp(nearby),anchor)
        assert out['success'] and out['position_error_m']<.005 and out['orientation_error_rad']<.10
    assert client.process.poll() is not None


@pytest.mark.parametrize('solver',['moveit_kdl','trac_ik','pink'])
def test_actual_native_position_only_and_bad_input_recovery(tmp_path,solver):
    tool=np.eye(4);tool[2,3]=.03
    with real_client(tmp_path,solver,mode='position_only',tool=tool) as client:
        q=np.array([0,-.4,1.2,.7707963267948966,0]);target=client.ik.tcp(q);bad=target.copy();bad[3,0]=1
        with pytest.raises(ExternalIKError):client._call(dict(op='solve',target=bad.tolist(),seed=q.tolist()))
        out=client.solve(target,q);assert out['success'] and out['native_pykdl_fk_max_difference']<1e-9
        assert client.identity['native_task_constraints']=='NOT_IMPLEMENTED_IN_THIS_ADAPTER'


def test_guarded_planar_bound_identifies_one_nominal_incompatibility():
    import importlib.util
    from workspace_analysis.robot.model import load_model
    from workspace_analysis.retargeting.reference_ik import ReferencePoseIK
    root=Path(__file__).resolve().parents[1]
    spec=importlib.util.spec_from_file_location('r3d_analysis_test',root/'experiments/analyze_r3d_results.py')
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    model=load_model(root/'config/workspace.yaml');tool=np.eye(4);tool[2,3]=.03
    ik=ReferencePoseIK(model,T_ee_tcp=tool);pose=ik.tcp([0,-.4,1.2,.7707963267948966,0])
    case=dict(port=pose.tolist(),goals=[pose.tolist() for _ in range(10)])
    assert module.planar_bound(model,tool,case)['status']=='NECESSARY_BOUND_DOES_NOT_EXCLUDE'
    port=pose.copy();port[:3,:3]=Rotation.from_euler('z',.175).as_matrix()@port[:3,:3]
    case['port']=port.tolist()
    bound=module.planar_bound(model,tool,case)
    assert bound['status']=='PROVEN_INCOMPATIBLE_ALIGNMENT_IN_NOMINAL_MODEL'
    assert .150<bound['axis_error_lower_bound_rad']<.152
    tool[0,3]=.01
    assert module.planar_bound(model,tool,case)['status']=='NOT_APPLICABLE_MODEL_STRUCTURE_OR_TOOL'
