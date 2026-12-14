"""Reuse R3-B/C RViz for frozen upstream IK comparison; no controller interface."""
import argparse,json,sys
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'workspace_analysis/src'));sys.path.insert(0,str(Path(__file__).parent))
from workspace_analysis.robot.model import load_model
from r3c_common import augment_synthetic_tool
from inspect_r3b_simulation import rviz,make_scene


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--experiment',type=Path,required=True);p.add_argument('--case',required=True)
    p.add_argument('--output-dir',type=Path,required=True);p.add_argument('--snapshot-executable',type=Path);p.add_argument('--seconds',type=float,default=0.)
    a=p.parse_args()
    if a.output_dir.exists():p.error('fresh output required')
    d=json.loads(a.experiment.read_text());case=next(c for c in d['cases'] if c['name']==a.case)
    base=load_model(ROOT/'workspace_analysis/config/workspace.yaml');model,_,_=augment_synthetic_tool(base,json.loads((ROOT/'workspace_analysis/config/r3c_stages.json').read_text()))
    assert model.metadata()['expanded_urdf_sha256']==d['metadata']['model']['expanded_urdf_sha256']
    rows=[dict(r,mode=r['method']) for r in d['rows'] if r['case']==a.case]
    a.output_dir.mkdir(parents=True);scene=make_scene(np.array(case['port']),a.output_dir/'scene.yaml')
    case=dict(case,cycle_candidates=True,legend_top_z=.57,display_orientation_axes=True,
        notice_text='R3D_SAVED_VLA_COUNTERFACTUAL' if case['group']=='saved_vla' else 'R3D_SYNTHETIC_UNCALIBRATED',
        trajectory_colors=[(.9,.25,.25,1),(.2,.7,1,1),(.8,.3,1,1),(.2,1,.4,1),(.15,.6,.25,1),(.95,.75,.1,1),(.9,.4,.1,1),(.1,1,1,1),(.15,.6,.7,1)])
    rviz(model,scene,case,rows,a.output_dir,a.snapshot_executable,a.seconds)
    (a.output_dir/'provenance.json').write_text(json.dumps(dict(case=a.case,input_source=case['input_source'],q0_provenance=case['q0_provenance'],
        model_sha256=model.metadata()['expanded_urdf_sha256'],reference_sha256=case['reference_sha256'],methods=[r['method'] for r in rows],
        orientation_arrows='TCP +Z insertion axis and +X latch at Alignment and second Insertion; colors are methods, white is reference',
        timing='VISUALIZATION_ONLY_NOT_TRAINING_ACTION_INTERVAL',collision='COLLISION_VALIDATION_DEFERRED',physical_motion='PHYSICAL_MOTION_NOT_RUN'),indent=2)+'\n')


if __name__=='__main__':main()
