"""Loopback research client. Writes replies privately, no motion interfaces."""
import base64, hashlib, io, json, os, sys, time
from PIL import Image, ImageOps
from pathlib import Path
from concurrent.futures import ThreadPoolExecutor
from urllib.request import Request, urlopen
import numpy as np
from deployment.local.phase18 import observation, codec, ResearchObservation
from vla_protocol.action import PolicyActionChunk


def compact(body):
    o=codec.loads(body,ResearchObservation)
    d=o.model_dump(mode='json')
    for im,record in zip(o.images,d['images']):
        buf=io.BytesIO()
        with Image.open(io.BytesIO(im.payload())) as rgb:
            ImageOps.pad(rgb,(224,224),method=Image.Resampling.BILINEAR).save(buf,format='PNG')
        data=buf.getvalue()
        sha=hashlib.sha256(data).hexdigest()
        record.update(width=224,height=224,sha256=sha,data_base64=base64.b64encode(data).decode())
        prov=d['timing_evidence']['camera_provenance'][im.camera_id]
        prov.update(source_png_sha256=im.sha256,sha256=sha,resize='PIL_bilinear_pad224')
    return codec.dumps(ResearchObservation.model_validate(d))


def submit(body, mode, folder, started, encoding):
    log = dict(mode=mode, encoding=encoding, size=len(body))
    try:
        o = codec.loads(body, ResearchObservation)
        log.update(id=o.request_id)
        port=19853
        if mode=='live' and os.environ.get('PI05_COMPACT')=='1':
            before=time.monotonic()
            body=compact(body)
            log.update(compact_s=time.monotonic()-before,source_bytes=log['size'],size=len(body))
            (folder/(o.request_id+'.json')).write_bytes(body)
            port=int(os.environ.get('PI05_LOCAL_PORT','19853'))
        req = Request(f'http://127.0.0.1:{port}/v1/inspect', data=body,
                      headers={'X-Mode':mode,'Content-Type':'application/json'})
        t = time.monotonic()
        with urlopen(req, timeout=60) as r:
            data = json.load(r)
        end = time.monotonic()
        chunk = PolicyActionChunk.model_validate(data['chunk'])
        assert chunk.request_id == o.request_id and not chunk.synthetic
        a = np.asarray(chunk.values)
        assert a.shape == (10,7) and np.isfinite(a).all()
        if mode=='replay':
            np.testing.assert_allclose(data['record']['direct'], a, atol=1e-6,rtol=0)
        log.update(rtt=end-t,e2e=end-started,**data)
    except Exception as e:
        log['error']=str(e)[:180]
    with (folder/(mode+'.jsonl')).open('a') as f:
        f.write(json.dumps(log)+'\n')
    print(mode,log.get('id'),log.get('error',log.get('rtt')),flush=True)
    return 'error' not in log


if __name__=='__main__':
    folder=Path(sys.argv.pop(1))
    if len(sys.argv)==2:
        submit(Path(sys.argv[1]).read_bytes(),'replay',folder,time.monotonic(),0)
    else:
        from deployment.local import stage1_inspection
        with ThreadPoolExecutor(max_workers=1) as pool:
            pending=None
            count=0
            def gate():
                global pending,count
                if pending is not None:
                    if not pending.done():
                        return 'wait'
                    count+=int(pending.result())
                    pending=None
                return 'stop' if count>=20 else 'ready'

            def send(body, start, encoding):
                global pending
                if len(json.loads(body)['images'])!=2:
                    with (folder/'live.jsonl').open('a') as f:
                        f.write(json.dumps(dict(id=json.loads(body)['request_id'],error='missing dual'))+'\n')
                    return
                pending=pool.submit(submit,body,'live',folder,start,encoding)
            stage1_inspection.main(on_record=send,gate=gate)
