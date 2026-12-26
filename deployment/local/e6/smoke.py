"""Private smoke run with explicitly synthetic predictions. Never pool with inference."""
from pathlib import Path
import json
import sys
import tempfile
from hashlib import sha256
import numpy as np
from .inputs import read_pair,conditions,noise
from .analyze import analyze,save,reference_rig,encode_state


def smoke(data,urdf,servo):
    rig = reference_rig(urdf,servo)
    records = [read_pair(data,i)[0] for i in range(3)]
    poses = [np.array(m["nominal_fk"]) for m in records]
    for m,T in zip(records,poses):
        np.testing.assert_allclose(encode_state(m,rig,mode="diagnostic")["task_state"]["nominal_T"],T,atol=1e-6)
    for r in map(json.loads,(data/"actions.jsonl").read_text().splitlines()):
        assert sha256(noise(r["seed"])).hexdigest()==r["noise_sha"]
    bounds = np.array([[-1.]*8,[1.]*8])
    with tempfile.TemporaryDirectory() as tmp:
        for stage in ("pilot","mapping","scan","center"):
            rows = []
            for i,m in enumerate(records[:3 if stage=="mapping" else 1]):
                for seed in ([7,19,41] if stage=="pilot" else [7]):
                    for k,flag,x in conditions(stage,poses,i,bounds):
                        a = np.zeros((10,7))
                        if flag:
                            a[:,0] = x[0]*.1
                        rows.append(dict(i=i,id=m["observation_id"],key=k,task="synthetic",stage=stage,
                            noise_sha=sha256(noise(seed)).hexdigest(),seed=seed,vocab="mock",git="mock",openpi="none",
                            checkpoint="none",stats="mock",bounds=bounds.tolist(),prompt="mock",image_sha=[],
                            truncated=False,a=a.tolist(),raw=np.pad(a,((0,0),(0,25))).tolist(),state=x.tolist(),
                            tokens=[int(flag)],bins=[0]*8,normalized=x.tolist(),outside=[False]*8,
                            length=1,cold=False,ms=0.,peak_bytes=None))
            values = analyze(rows,rig,records)
            out = Path(tmp)/stage
            save(out,rows,values)
            print(stage,len(values),len(list(out.glob("figures/*.png"))))
            assert all(v["H"]==10 for v in values if v["magnitude"]==0.)
            assert all(v["repeat_l2"] in (None,0.) for v in values)


if __name__=="__main__":
    smoke(*map(Path,sys.argv[1:]))
