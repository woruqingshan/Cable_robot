"""ROS-free regression tests. No commands, model or hardware."""
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np

from . import settings, strict_h3 as strict
from ..vla_experiment import report


class Tests(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.p = np.array([502,759,156,227,501,489])

    def test_profile(self):
        c = settings.load()
        c["workspace"]["chassis_margin_mm"] = 5
        strict.configure(c)
        settings.validate(c)
        for key in ("geometry_policy", "candidate_policy"):
            self.assertEqual(c["experiment"][key], "stop")
        c["action"]["execution_horizon"] = 1
        with self.assertRaises(ValueError):
            strict.configure(c)

    def plan(self, link="link2", clear=True, sign=1):
        limits = np.array([[-2., 2.]]*5)
        rig = SimpleNamespace(ik=SimpleNamespace(limits=limits.copy()),
            q=lambda p: np.radians(-.24*(p[:5]-500)),
            fk=lambda p: np.array([[1,0,0,-sign*p[1]],[0,1,0,0],[0,0,1,0],[0,0,0,1]]))
        def build(tr, path):
            q = self.p[:5].copy()
            if tr is rig:
                q[1] = 776
            else:
                self.assertAlmostEqual(tr.ik.limits[1,0], np.radians(-.24*267))
                q[1] = 767
            path.write_text(str(q[1]))
            return q, {}
        def review(q):
            return dict(clear=bool(q[1]==767 and clear), limiting_bound=dict(link=link,
                        part="back_shell_black_link", bound_mm=2.643))
        try:
            return strict.select_plan(rig,self.p,dict(mm=[-8,0,0]),self.root,build,review,
                                      lambda f,d:f.write_text(json.dumps(d)))
        finally:
            np.testing.assert_array_equal(rig.ik.limits, limits)

    def test_replacement_audit(self):
        q, plan = self.plan()
        self.assertEqual(plan["ik_variant"], "bounded_j2")
        self.assertEqual(q[1], 767)
        self.assertEqual((self.root/"primary_ik.json").read_text(),"776")
        self.assertEqual((self.root/"ik.json").read_text(),"767")

    def test_reject_both(self):
        with self.assertRaisesRegex(ValueError,"alternative rejected"):
            self.plan(clear=False)

    def test_do_not_redirect(self):
        with self.assertRaisesRegex(ValueError,"no forward progress"):
            self.plan(sign=-1)

    def test_unrelated_contact(self):
        with self.assertRaisesRegex(ValueError,"chassis envelope"):
            self.plan(link="link3")
        self.assertFalse((self.root/"alternative_ik.json").exists())

    def slow(self, changes, gap=100, guard=lambda:None):
        rows = [[i,0,i*100,*self.p] for i in range(3)]
        builds = []
        def build(p, path):
            builds.append(p.tolist())
            return p[:5]+1, {}
        def read():
            p = self.p.copy()
            change = changes.pop(0)
            if isinstance(change, tuple):
                p[change[0]] += change[1]
            else:
                p[0] += change
            return [rows[-1][0]+1,0,rows[-1][2]+gap,*p]
        class Job:
            def __init__(self, f, *args):
                self.out = f(*args)
                self.polls = 0
            def done(self):
                self.polls += 1
                return self.polls > 1 or not changes
            def result(self):
                return self.out
        with (patch.object(strict.ThreadPoolExecutor,"submit",side_effect=Job),
              patch.object(strict,"wait"), patch.object(strict.time,"monotonic_ns",return_value=200)):
            p,q,plan = strict.prepare(build,self.root,rows,SimpleNamespace(next=read),
                lambda rows,t:np.array(rows[-1][3:]),guard,self.p,3,500,300)
        np.testing.assert_array_equal(q,p[:5]+1)
        return builds,plan

    def test_refresh_same_start(self):
        builds,plan = self.slow([0])
        self.assertEqual(len(builds),1)
        self.assertEqual(plan["anchor_sequence"],3)

    def test_replan_changed_start(self):
        builds,plan = self.slow([1])
        self.assertEqual(builds[1][0],503)
        self.assertEqual(plan["replans"],1)

    def test_return_to_reviewed_start(self):
        builds,plan = self.slow([1,0])
        self.assertEqual(len(builds),2)
        self.assertEqual(plan["review_folder"],self.root.name)
        self.assertEqual(plan["anchor_sequence"],4)
        self.assertEqual(plan["last_feedback"],self.p.tolist())

    def test_new_axis_rechecked(self):
        builds,plan = self.slow([1,(2,1)])
        self.assertEqual(len(builds),3)
        self.assertEqual(plan["review_folder"],"replan2")
        self.assertEqual(plan["last_feedback"][2],int(self.p[2])+1)

    def test_hold_uses_latest_feedback(self):
        builds,plan = self.slow([(5,1)])
        self.assertEqual(len(builds),1)
        self.assertEqual(plan["start"][5],490)

    def test_no_walking_past_initial_tolerance(self):
        with self.assertRaisesRegex(ValueError,"unexpected change"):
            self.slow([1,2,3,4])
        audit = [json.loads(line) for line in (self.root/"anchors.jsonl").read_text().splitlines()]
        self.assertEqual(audit[-1]["event"],"failed")
        self.assertEqual(audit[-1]["measured"][0],506)
        self.assertEqual(audit[-1]["from_first"][0],4)

    def test_feedback_gap(self):
        with self.assertRaisesRegex(ValueError,"feedback gap"):
            self.slow([0],501)

    def test_expiry_prevents_cached_selection(self):
        changes=[1,0]
        def guard():
            if not changes:
                raise ValueError("expired chunk")
        with self.assertRaisesRegex(ValueError,"expired chunk"):
            self.slow(changes,guard=guard)

    def test_stop_during_review(self):
        changes=[1]
        def guard():
            if not changes:
                raise ValueError("operator STOP")
        with self.assertRaisesRegex(ValueError,"operator STOP"):
            self.slow(changes,guard=guard)

    def test_summary(self):
        status = dict(strict_h3=True,live=True,phase="finished",total=30,done=30,horizon=3,
                      full_chunk=30,sent=90)
        (self.root/"status.json").write_text(json.dumps(status))
        for i in range(30):
            folder = self.root/f"obs{i:02}"
            folder.mkdir()
            (folder/"reply.json").write_text("{}")
            for j in range(1,4):
                sub = folder/f"step{j:02}"
                sub.mkdir()
                (sub/"result.json").write_text("{}")
        with patch("builtins.print"):
            report(self.root)
        s = json.loads((self.root/"summary.json").read_text())
        self.assertTrue(s["strict_h3_pass"])
        self.assertTrue(s["strict_h3_30_pass"])
        self.assertTrue(strict.passed(dict(s,total=1,done=1,decisions=1,full_chunk=1,sent=3,completed_steps=3)))
        for change in (dict(total=0,done=0,decisions=0,full_chunk=0,sent=0,completed_steps=0),
                       dict(completed_steps=89),dict(live=False),dict(stale_start=1),
                       dict(phase="stopped"),dict(strict_h3=False),
                       dict(full_chunk=2,sent=7,completed_steps=7,partial_chunk=1,inference_only=27)):
            self.assertFalse(strict.passed(dict(s,**change)))
