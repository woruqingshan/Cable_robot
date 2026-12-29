"""One live dual observation from the existing read-only JetRover collector."""
import json
import sys
from pathlib import Path
from .live import PROMPT


def main(root):
    from deployment.local import stage1_inspection as stage
    from deployment.local.analyze_phase12_drift import rig
    import numpy as np
    root.mkdir(mode=0o700,exist_ok=False)
    path=root/"request.json"
    def take(body,*args):
        if len(json.loads(body)["images"])==2:
            with path.open("xb") as f:
                f.write(body)
    sys.argv=[sys.argv[0],"--output",str(root/"obs"),"--seconds","10","--camera-id","wrist_rgb",
              "--environment-camera-topic","/environment/rgb/image_raw",
              "--camera-pairing-basis","host_receive_diagnostic","--camera-identities",
              str(Path.home()/"zsy_projects/data/experiments/dual_camera_20261211/camera_identities.json"),
              "--feedback-pairing-policy","bounded_wait","--model-id","pi05_libero","--instruction",PROMPT]
    stage.main(on_record=take,gate=lambda:"stop" if path.exists() else "ready")
    if not path.exists():
        raise ValueError("no dual observation; inspect available sensor records")
    d=json.loads(path.read_bytes())
    tr=rig()
    p=np.asarray(d["conversion_evidence"]["raw_pulses"])
    np.testing.assert_allclose(tr.q(p),d["joints"]["positions"],atol=1e-7)
    (root/"fk.json").write_text(json.dumps(tr.fk(p).tolist()))
    print(d["request_id"],p)


if __name__=="__main__":
    main(Path(sys.argv[1]))
