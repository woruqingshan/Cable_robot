"""Private reconstruction with the same frozen OpenPI input transforms."""
import sys, hashlib, json
from pathlib import Path
from PIL import Image, ImageDraw
import numpy as np
from openpi import transforms as t
from openpi.training import config, checkpoints
from openpi.models.model import Observation
from vla_protocol import codec
from vla_protocol.research import ResearchObservation
from vla_server.libero_camera import LiberoCameraAdapter,LiberoCameraConfig

root,ck=map(Path,sys.argv[1:])
cfg=config.get_config('pi05_libero')
d=cfg.data.create(cfg.assets_dirs,cfg.model)
stats=checkpoints.load_norm_stats(ck/'assets',d.asset_id)
canvas=Image.new('RGB',(800,1000),'#102132')
draw=ImageDraw.Draw(canvas)
audit=[]
for i,path in enumerate([root/'replay.json',min(root.glob('????????????????????????????????.json'),key=lambda p:p.stat().st_mtime)]):
    o=codec.loads(path.read_bytes(),ResearchObservation)
    x=LiberoCameraAdapter(LiberoCameraConfig(allow_host_receive_diagnostic=True)).bind(o).images
    f={**x,'observation/state':np.zeros(8,np.float32),'prompt':o.instruction}
    for transform in [*d.data_transforms.inputs,t.Normalize(stats,use_quantiles=d.use_quantile_norm),*d.model_transforms.inputs]:
        f=transform(f)
    import jax, jax.numpy as jnp
    inputs=Observation.from_dict(jax.tree.map(lambda v:jnp.asarray(v)[None,...],f))
    for j,(key,name) in enumerate([('observation/image','base_0_rgb'),('observation/wrist_image','left_wrist_0_rgb')]):
        img=Image.fromarray(x[key])
        img.thumbnail((510,220))
        ar=np.asarray(inputs.images[name])[0]
        y=i*500+j*250
        draw.text((15,y+5),('Replay' if not i else 'Live')+'    '+key+'    ->    '+name,fill='white')
        canvas.paste(img,(15,y+24))
        canvas.paste(Image.fromarray(np.rint(127.5*(ar+1)).astype('uint8')),(550,y+24))
        audit.append(dict(id=o.request_id,name=name,shape=ar.shape,sha=hashlib.sha256(ar.tobytes()).hexdigest(),limits=[float(ar.min()),float(ar.max())]))
canvas.save(root/'images.png')
(root/'audit.json').write_text(json.dumps(audit))
