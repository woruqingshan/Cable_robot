"""Independent saved-output validation and model-specific feasibility reasoning.

The planar-arm invariant is geometry analysis, not an IK algorithm. Its proof
is guarded by the exact vendor chain and the declared axial TCP transform.
"""
import argparse,json,sys
from pathlib import Path
from hashlib import sha256
import numpy as np
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'workspace_analysis/src'));sys.path.insert(0,str(Path(__file__).parent))
from workspace_analysis.robot.model import load_model
from workspace_analysis.retargeting.reference_ik import ReferencePoseIK
from workspace_analysis.retargeting.stage_constraints import load_schedule,evaluate_stage_path
from workspace_analysis.retargeting.task_constraints import TaskGeometry
from run_r3d_comparison import request_for
from r3c_common import augment_synthetic_tool


def planar_bound(model,tool,case):
    chain=model.chain
    axes={j.name:j.axis for j in chain if j.kind!='fixed'}
    structural=(axes=={'joint1':(0.,0.,-1.),'joint2':(0.,1.,0.),'joint3':(0.,1.,0.),'joint4':(0.,1.,0.),'joint5':(0.,0.,-1.)}
        and all(np.array_equal(j.rpy,(0.,0.,0.)) for j in chain)
        and all(j.xyz[0]==0 and j.xyz[1]==0 for j in chain if j.name!='joint1')
        and np.array_equal(tool[:3,:3],np.eye(3)) and np.array_equal(tool[:2,3],[0,0]))
    if not structural:return dict(status='NOT_APPLICABLE_MODEL_STRUCTURE_OR_TOOL')
    shoulder=np.array(model.joints['joint1'].xyz);goal=np.array(case['goals'][4]);port=np.array(case['port']);axis=port[:3,2]
    radial=goal[:2,3]-shoulder[:2];radius=float(np.linalg.norm(radial))
    if radius<=.005 or abs(axis[2])>1e-9:return dict(status='NOT_APPLICABLE_TARGET_GEOMETRY')
    phi=float(np.arctan2(radial[1],radial[0]));psi=float(np.arctan2(axis[1],axis[0]))
    plane_angle=float(np.arcsin(abs(np.sin(psi-phi))))
    allowed_plane_change=float(np.arcsin(.005/radius));lower=max(plane_angle-allowed_plane_change,0.)
    return dict(status='PROVEN_INCOMPATIBLE_ALIGNMENT_IN_NOMINAL_MODEL' if lower>.10+1e-9 else 'NECESSARY_BOUND_DOES_NOT_EXCLUDE',
        model_sha256=model.metadata()['expanded_urdf_sha256'],shoulder_base_m=shoulder.tolist(),target_radial_distance_m=radius,
        horizontal_axis_vs_position_plane_rad=plane_angle,position_budget_m=.005,max_plane_change_rad=allowed_plane_change,
        axis_error_lower_bound_rad=lower,axis_acceptance_rad=.10,
        formula='lower=max(0, asin(abs(sin(axis_azimuth-position_azimuth)))-asin(position_budget/radius))',
        proof_scope='All arm translations after joint1 are axial; joints2-4 rotate about Y; joint5 is Z-roll; axial tool preserves the vertical radial plane. Position within 5mm can change that plane azimuth by at most asin(5mm/r). No collision or physical calibration claim.')


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--experiment',type=Path,required=True);p.add_argument('--output-dir',type=Path,required=True);a=p.parse_args()
    if a.output_dir.exists():p.error('fresh output required')
    d=json.loads(a.experiment.read_text());base=load_model(ROOT/'workspace_analysis/config/workspace.yaml')
    model,tool,_=augment_synthetic_tool(base,json.loads((ROOT/'workspace_analysis/config/r3c_stages.json').read_text()))
    assert model.metadata()['expanded_urdf_sha256']==d['metadata']['model']['expanded_urdf_sha256']
    ik=ReferencePoseIK(model,T_ee_tcp=tool);cases={c['name']:c for c in d['cases']}
    poses=0;maximum=0.;native_delta=0.;witness_poses=0
    for row in d['rows']+d['diagnostics']:
        case=cases[row['case']];req=request_for(model,tool,case);assert req.reference_sha256()==row['reference_sha256']==case['reference_sha256']
        fresh=evaluate_stage_path(ik,case['goals'],case['q0'],row['q_candidate_rad'],req.schedule)
        for old,new in zip(row['steps'],fresh):
            diff=max(abs(old['position_m']-new['position_m']),abs(old['orientation_rad']-new['orientation_rad']));maximum=max(maximum,diff)
            assert diff<1e-10 and old['strict_pose_pass']==new['strict_pose_pass'] and old['stage_task_pass']==new['stage_task_pass']
            poses+=1
        assert row['strict_complete']==bool(row['solver_accepted'] and all(s['strict_pose_pass'] for s in fresh))
        assert row['task_complete']==bool(row['solver_accepted'] and all(s['stage_task_pass'] for s in fresh))
        if row['method'] not in ['R2_weighted','R3_horizon','R3C_stage']:
            for angles,native in zip(row['q_candidate_rad'],row['native']):
                diff=float(abs(ik.tcp(angles)-np.array(native['native_fk'])).max());native_delta=max(native_delta,diff);assert diff<1e-8
    export=json.loads((ROOT/'docs/model_adaptation/results/r17_r2_action_export.json').read_text())
    genuine_ids={sample['action']['action_id']:sample['action']['values'] for sample in export['runs'].values()}
    for case in cases.values():
        if case['witness_q_rad'] is not None:
            fresh=evaluate_stage_path(ik,case['goals'],case['q0'],case['witness_q_rad'],load_schedule(TaskGeometry(T_base_port=case['port'])))
            assert all(s['strict_pose_pass'] and s['stage_task_pass'] for s in fresh)
            assert max(float(abs(ik.tcp(q)-np.array(t)).max()) for q,t in zip(case['witness_q_rad'],case['goals']))<1e-12;witness_poses+=10
        if case['group']=='saved_vla':
            assert case['action']['values']==genuine_ids[case['action']['action_id']]
            assert not case['original_observation_q0_available'] and not case['source_ee_state_available'] and not case['frame_map_calibrated']
    bounds={name:planar_bound(model,tool,c) for name,c in cases.items() if c['group']!='saved_vla'}
    assert bounds['front_axis_perturbation']['status']=='PROVEN_INCOMPATIBLE_ALIGNMENT_IN_NOMINAL_MODEL'
    # Numerical independent FK cross-check corroborates, rather than replaces, the structural proof.
    rng=np.random.default_rng(20261214);cross=0.
    for _ in range(64):
        q=rng.uniform(model.limits[:,0],model.limits[:,1]);pose=ik.tcp(q);r=pose[:2,3]-np.array(model.joints['joint1'].xyz)[:2]
        cross=max(cross,abs(float(r[0]*pose[1,2]-r[1]*pose[0,2])))
    assert cross<1e-10
    result=dict(experiment_sha256=sha256(a.experiment.read_bytes()).hexdigest(),independently_rechecked_poses=poses,
        maximum_stored_pose_residual_difference=maximum,maximum_native_pykdl_fk_difference=native_delta,verified_witness_poses=witness_poses,
        genuine_action_values_preserved=True,planar_invariant_64_fk_max_cross_m=cross,feasibility_bounds=bounds,
        interpretation='Native NO_IK_SOLUTION alone is not proof; only the guarded geometric bound establishes this one nominal-model incompatibility.',
        collision='COLLISION_VALIDATION_DEFERRED',physical_motion='PHYSICAL_MOTION_NOT_RUN')
    a.output_dir.mkdir(parents=True);(a.output_dir/'verification.json').write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps({k:v for k,v in result.items() if k!='feasibility_bounds'}),flush=True)


if __name__=='__main__':main()
