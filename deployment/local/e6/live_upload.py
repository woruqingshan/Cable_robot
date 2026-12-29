"""Send the native dual research envelope through an existing loopback SSH forward."""
from hashlib import sha256
from pathlib import Path
import json
import sys
from urllib.request import Request, urlopen


def submit(path):
    body=path.read_bytes()
    r=json.loads(body)
    h=sha256(body).hexdigest()
    req=Request("http://127.0.0.1:19853/v1/inspect",data=body,
                headers={"X-SHA256":h,"Content-Type":"application/json"})
    with urlopen(req,timeout=50) as f:
        meta=json.load(f)
    expected=dict(id=r["request_id"],sha=h,joints=r["joints"]["positions"],
        gripper=r["gripper"]["position"],pulse=r["conversion_evidence"]["raw_pulses"],
        prompt=r["instruction"],images={a["camera_id"]:[a["width"],a["height"],a["sha256"]]
                                        for a in r["images"]})
    if meta!=expected:
        raise ValueError("cloud input mismatch")
    print("MATCH",meta["id"])


if __name__=="__main__":
    submit(Path(sys.argv[1]))
