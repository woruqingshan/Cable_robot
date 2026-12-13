"""Reuse R3-B RViz for five-method stage comparison; no controller publishers."""
import argparse,json,sys
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/"workspace_analysis/src"));sys.path.insert(0,str(Path(__file__).parent))
from workspace_analysis.robot.model import load_model
from workspace_analysis.scene.schema import load_scene
from r3c_common import augment_synthetic_tool
from inspect_r3b_simulation import make_scene,rviz


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--experiment',type=Path,required=True)
    p.add_argument('--case',required=True);p.add_argument('--output-dir',type=Path,required=True)
    p.add_argument('--snapshot-executable',type=Path);p.add_argument('--seconds',type=float,default=0.)
    args=p.parse_args()
    if args.output_dir.exists():p.error('fresh output required')
    data=json.loads(args.experiment.read_text());case=next(c for c in data['cases'] if c['name']==args.case)
    result=next(r for r in data['results'] if r['case']==args.case)
    base=load_model(ROOT/'workspace_analysis/config/workspace.yaml')
    if case['tool_kind']=='synthetic':model,_,_=augment_synthetic_tool(base,json.loads((ROOT/'workspace_analysis/config/r3c_stages.json').read_text()))
    else:model=base
    if model.metadata()['expanded_urdf_sha256']!=result['native_identity']['urdf_sha256']:raise ValueError('model identity mismatch')
    modes=['R2_weighted','R2_position_only','R3_horizon','R3_task','R3C_stage'];rows=[next(r for r in result['rows'] if r['mode']==mode) for mode in modes]
    case=dict(case);case['cycle_candidates']=True;case['collision_points']=[point for r in rows for point in r['collision']['points_base_m']][:120]
    args.output_dir.mkdir(parents=True)
    scene_path=args.experiment.parent/'scenes'/args.case/'scene.yaml'
    if scene_path.is_file():
        scene=load_scene(scene_path)
        (args.output_dir/'scene.yaml').write_bytes(scene_path.read_bytes())
    else:scene=make_scene(np.array(case['port']),args.output_dir/'scene.yaml')
    assert scene.canonical_scene_sha256==result['scene_sha256']
    rviz(model,scene,case,rows,args.output_dir,args.snapshot_executable,args.seconds)
    (args.output_dir/'provenance.json').write_text(json.dumps(dict(case=args.case,input_source=case['input_source'],
        q0_provenance=case['q0_provenance'],candidate_display='cycles all five JointState candidates; timing visualization only',stage_labels='EXPLICIT_SYNTHETIC',collision_points='actual Native FCL environment contact samples across trajectory, not instantaneous contacts',
        scene_sha256=scene.canonical_scene_sha256,physical_motion='PHYSICAL_MOTION_NOT_RUN'),indent=2)+'\n')


if __name__=='__main__':main()
