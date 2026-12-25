"""Independent live Tag measurement for single-joint research."""
import time, os, json
from pathlib import Path
from deployment.local.phase1_supervised import require

def checkpoint():
    data=json.loads((Path(os.environ["TAG_RUN"])/"live.json").read_text())
    tags=data["tag"]
    require(0<=time.monotonic_ns()-data["t"]<300000000 and len(tags)==1,"no fresh tag")
    tag=tags[0]
    require(tag['id']==0 and tag['front'] and not tag['ambiguous']
            and tag['rms_px']<.5 and min(tag['edges_px'])>20,"poor Tag pose")
    return dict(layout="tag24",t=data["t"],tag=tag)
