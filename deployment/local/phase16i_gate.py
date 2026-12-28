"""Independent live Tag measurement for single-joint research."""
import time, os, json
from pathlib import Path
from deployment.local.phase1_supervised import require

def checkpoint():
    data=json.loads((Path(os.environ["TAG_RUN"])/"live.json").read_text())
    return validate(data)


def dispatch_checkpoint():
    """I7 only. A missed frame can follow a still-fresh detection."""
    root = Path(os.environ["TAG_RUN"])
    live = json.loads((root/"live.json").read_text())
    if live["tag"]:
        return validate(live)
    with (root/"tag.jsonl").open("rb") as f:
        offset = max(0, f.seek(0, 2) - 32768)
        f.seek(offset)
        if offset:
            f.readline()
        rows = f.readlines()
    missing = 1
    for line in reversed(rows):
        if not line.endswith(b"\n"):
            continue
        row = json.loads(line)
        if row["t"] == live["t"]:
            continue
        if row["tag"]:
            return dict(validate(row), newer_misses=missing, latest_t=live["t"])
        missing += 1
    raise ValueError("no fresh tag")


def validate(data):
    tags=data["tag"]
    require(0<=time.monotonic_ns()-data["t"]<300000000 and len(tags)==1,"no fresh tag")
    tag=tags[0]
    require(tag['id']==0 and tag['front'] and not tag['ambiguous']
            and tag['rms_px']<.5 and min(tag['edges_px'])>20,"poor Tag pose")
    return dict(layout="tag24",t=data["t"],tag=tag)
