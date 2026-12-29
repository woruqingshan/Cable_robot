"""One persistent dual-image subscriber. Accept only frames after each capture request."""
import json
import os
from pathlib import Path
import sys
import time
from deployment.local import stage1_inspection as stage
import yaml


def collect(root):
    c=yaml.safe_load((root/"effective_config.yaml").read_text())
    parent=os.getppid()
    trigger=root/"capture"
    def gate():
        if (root/"finish").exists() or os.getppid()!=parent or parent==1:
            return "stop"
        return "ready" if trigger.exists() else "wait"
    def record(body,*_):
        o=json.loads(body)
        t=o["timing_evidence"]
        label,after=trigger.read_text().split()
        if len(o["images"])!=2 or min(t["environment_receive_monotonic_s"],
            t["wrist_receive_monotonic_s"],o["feedback_report"]["channels"][0]["read_started_at_ns"]/1e9)<float(after):
            return
        path=root/label/"request.json"
        path.with_suffix(".tmp").write_bytes(body)
        trigger.unlink()
        path.with_suffix(".tmp").replace(path)
    sys.argv=[sys.argv[0],"--output",str(root/"sensor"),"--seconds","0","--camera-id","wrist_rgb",
              "--environment-camera-topic","/environment/rgb/image_raw",
              "--camera-pairing-basis","host_receive_diagnostic","--camera-identities",
              str(Path.home()/"zsy_projects/data/experiments/dual_camera_20261211/camera_identities.json"),
              "--feedback-pairing-policy","bounded_wait","--sensor-record-hz","0.2",
              "--model-id","pi05_libero","--instruction",c["experiment"]["prompt"]]
    stage.main(on_record=record,gate=gate)


if __name__=="__main__":
    collect(Path(sys.argv[1]))
