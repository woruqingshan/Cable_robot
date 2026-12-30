"""Exercise the live control flow with synthetic sensors and no actuator imports."""
import importlib.util
import json
import os
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import time
from types import SimpleNamespace as NS
import unittest
from unittest.mock import patch

import numpy as np

import deployment.local as local
from ..vla_experiment import report
from . import settings, clearance


def save(path, value):
    path.write_text(json.dumps(value, default=lambda x: x.tolist()))


@unittest.skipUnless(Path("/proc/self/status").exists(), "session reads Linux process statistics")
class Session(unittest.TestCase):
    def simulate(self, cycles, error=None):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        root = Path(temp.name)
        save(root/"metadata.json", {})
        c = settings.load()
        c["experiment"]["cycles"] = cycles
        c["workspace"]["chassis_margin_mm"] = 5
        c["workspace"]["site_mm"] = [[-100,100],[-100,100],[100,300]]
        pos = np.array([500]*6)
        calls, moves = [], []
        pose = np.eye(4)
        pose[2,3] = .2
        tr = NS(q=lambda p:p[:5], fk=lambda p:pose.copy())

        class Sensor:
            pid = os.getpid()

            def poll(self):
                folder = root/(root/"capture").read_text().split()[0]
                t = time.monotonic()
                save(folder/"request.json",dict(request_id=folder.name,
                     conversion_evidence=dict(raw_pulses=pos),joints=dict(positions=pos[:5]),
                     timing_evidence=dict(environment_receive_monotonic_s=t,wrist_receive_monotonic_s=t),
                     feedback_report=dict(channels=[dict(read_started_at_ns=time.monotonic_ns())])))

            def wait(self, **kwargs):
                pass

        class Stream:
            def __init__(self, node):
                self.seq = 0

            def next(self, **kwargs):
                self.seq += 1
                self.last = self.seq, time.monotonic_ns()
                return [self.seq,0,self.last[1],*pos]

            def close(self):
                pass

        def infer(folder, config, reference, *, run_id=None):
            calls.append((folder.name,run_id))
            if run_id and error=="warmup":
                raise ValueError("warmup unavailable")
            reply = dict(id=folder.name, a=[[0]*7]*10, timing={}, workspace_scale=[1]*3,
                         ms=46000 if run_id else 150, rtt=48 if run_id else 1)
            save(folder/"reply.json",reply)
            return reply

        def adapt(reply):
            self.assertNotEqual(reply["id"], "warmup")
            return [dict(mm=[1,0,0], deg=[0,0,0])]*10

        def candidate(tr,p,*args):
            q = p[:5].copy()
            q[0] = 1001-q[0]
            return dict(pulse=q)

        def move(node,arm,stream,tr,p,q,plan,servo,seen,root,audit):
            np.testing.assert_array_equal(p,pos)
            self.assertNotEqual(plan["id"],"warmup")
            moves.append((plan["id"],plan["index"]))
            audit("sent",time.monotonic_ns(),p)
            pos[:5] = q
            audit("feedback",time.monotonic_ns(),pos)
            return pos.copy()

        def review(p,q,margin):
            ok = not (error=="geometry" and len(moves)==1 and p[0]!=q[0])
            return dict(clear=ok,limiting_bound=dict(link="link3",part="fixture"))

        def noop(*args):
            pass

        jm = NS(run=lambda supervised:supervised(None,tr,None,[[]]), controller=noop,
                owner=lambda:[None]*3+["idc-vendor-feedback-full-mock"], Stream=Stream,
                anchor=lambda rows,t:np.array(rows[-1][3:]), check_paths=noop, plan=lambda *a:{},
                move=move, interrupt=noop, POLICY=NS(gap_ns=500000000,fresh_ns=300000000))
        loop = NS(region_for=lambda *a:{},adapt=adapt,candidate=candidate,infer=infer,
                  require=settings.check,review_path=noop,save=save)
        spec = importlib.util.spec_from_file_location(__package__+"._test_demo",
                                                       Path(__file__).with_name("demo.py"))
        demo = importlib.util.module_from_spec(spec)
        with patch.object(local,"jet_manual",jm,create=True), patch.dict(sys.modules,{__package__+".loop":loop}):
            spec.loader.exec_module(demo)
        demo.subprocess = NS(Popen=lambda *a,**kw:Sensor(), DEVNULL=None)
        demo.sys = NS(stdin=NS(isatty=lambda:True),executable="")
        demo.time = NS(monotonic=time.monotonic,monotonic_ns=time.monotonic_ns,time=time.time,sleep=noop)
        with (patch.object(clearance,"Chassis",lambda tr,profile:NS(review=review,evidence=dict(chassis_profile=profile))),
              patch("builtins.print")):
            if error=="warmup":
                with self.assertRaisesRegex(ValueError,"warmup unavailable"):
                    demo.run(root,c,True,strict_h3=True,chassis_profile="no-screen")
            else:
                demo.run(root,c,True,strict_h3=True,chassis_profile="no-screen")
            report(root)
        self.assertEqual(calls[0],("warmup",root.name+"-warmup"))
        self.assertTrue(all(key is None for _,key in calls[1:]))
        self.assertFalse(list((root/"warmup").glob("step*")))
        return json.loads((root/"summary.json").read_text()), moves

    def test_configured_length(self):
        for n in (5,30):
            s,moves = self.simulate(n)
            self.assertEqual(moves,[(f"obs{i:02}",j) for i in range(n) for j in range(3)])
            self.assertEqual((s["warmup_decisions"],s["decisions"],s["completed_steps"]),(1,n,3*n))
            self.assertEqual(s["tracking_mm"]["count"],3*n)
            self.assertTrue(s["strict_h3_pass"])
            self.assertEqual(s["strict_h3_30_pass"],n==30)

    def test_warmup_failure(self):
        s,moves = self.simulate(30,"warmup")
        self.assertEqual((s["phase"],s["decisions"],moves),("service_fault",0,[]))
        self.assertFalse(s["strict_h3_pass"])

    def test_blocked_second_step(self):
        s,moves = self.simulate(30,"geometry")
        self.assertEqual((s["phase"],s["decisions"],s["partial_chunk"]),("stopped",1,1))
        self.assertEqual(moves,[("obs00",0)])
        self.assertFalse(s["strict_h3_pass"])
