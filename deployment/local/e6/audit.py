"""Regenerate the historical state-bin audit, without images or model inference."""
from pathlib import Path
import json
import csv
import sys
import numpy as np


def audit(source,out):
    records = json.loads(source.read_text())
    out.mkdir(parents=True,exist_ok=True)
    (out/"figures").mkdir(exist_ok=True)
    rows = []
    for seed in ("7","19","41"):
        base = records[seed]["S0"]
        for j in range(5):
            r = records[seed]["S"+str(j)]
            x = np.asarray(r["normalized"][:8])
            bins = np.digitize(x,np.linspace(-1,1,257)[:-1])-1
            rows.append([seed,"S"+str(j),*bins.tolist(),int(sum(abs(x)>1)),
                         round(float(np.linalg.norm(x-base["normalized"][:8])),6),
                         int(r["tokens"]!=base["tokens"]),float(np.linalg.norm(np.subtract(r["a"],base["a"])))])
    with (out/"metrics.csv").open("w") as f:
        w = csv.writer(f,lineterminator="\n")
        w.writerow("seed group x y z rx ry rz g1 g2 outside normalized_l2 false_tokens_changed false_decoded_l2".split())
        w.writerows(rows)
    assert rows[:5]==[["7",*v[1:]] for v in rows[5:10]]==[["7",*v[1:]] for v in rows[10:]]
    summary = dict(source="Phase18C archived False",seeds=3,observations=1,new_inferences=0,
                   distinct_bin_vectors=len({tuple(v[2:10]) for v in rows}),true_token_ids=None,
                   decode_changes=sum(v[-1]!=0 for v in rows),token_changes=sum(v[-2] for v in rows))
    (out/"summary.json").write_text(json.dumps(summary,indent=2)+"\n")
    lines = ['<svg xmlns="http://www.w3.org/2000/svg" width="940" height="480">',
             '<rect width="940" height="480" fill="#f4f7fc"/><g font-family="sans-serif" fill="#172e45">',
             '<text x="32" y="44" font-size="24">State bins from archived inputs   /   one observation, three seeds</text>',
             '<text x="32" y="80">False   ·   task + newline                    True   ·   Task + State bins + Action (before tokenization)</text>']
    for k,name in enumerate("X Y Z Rx Ry Rz G1 G2".split()):
        x = 248+k*83
        lines.append(f'<text x="{x}" y="128">{name}</text>')
        for i,title in enumerate(["Zero","Nominal FK","Zero + X","Zero + Rx","Zero + fingers"]):
            y = 168+48*i
            n = rows[i][2+k]
            color = "#ffdbb8" if n in (-1,255) else "#94e1d5" if n!=rows[0][2+k] else "#dfe8f1"
            if k==0:
                lines.append(f'<text x="32" y="{y}">S{i}   {title}</text>')
            lines.append(f'<rect x="{x-17}" y="{y-25}" width="78" height="41" fill="{color}"/><text x="{x}" y="{y}">{n}</text>')
    lines.extend(['<text x="32" y="423">Teal = changed from S0   /   Orange = extreme bin (-1 or 255). S3 and S0 are identical.</text>',
                  '<text x="32" y="451">Derived from logged normalized values. No True inference or vocabulary IDs measured.</text></g></svg>'])
    (out/"figures/bins.svg").write_text("\n".join(lines)+"\n")


if __name__=="__main__":
    audit(*map(Path,sys.argv[1:]))
