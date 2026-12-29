import json
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np

from . import settings, semantics
from .clearance import refine
from .evaluate import LANGUAGE


class ExperimentTests(unittest.TestCase):
    def test_site(self):
        c = settings.load()
        center = [142.124, 1.47, 325.212]
        c["workspace"]["chassis_margin_mm"] = 5
        settings.site_override(c,"config",False,[-60,145,-80,80,180,450])
        audit = settings.resolve(c,center,True)
        self.assertAlmostEqual(audit["travel_from_start_mm"][0][1],2.876)
        with self.assertRaises(ValueError):
            settings.site_override(c,"run",True,None)
        settings.site_override(c,"preview",True,None)
        np.testing.assert_allclose(settings.resolve(c,center,False)["travel_from_start_mm"],300)
        with self.assertRaises(ValueError):
            settings.resolve(c,center,True)
        with self.assertRaises(ValueError):
            settings.site_override(c,"run",False,[-60,0,80,-80,180,450])

    def test_diagonal_clearance(self):
        pts = np.array([[0.,0,0],[1,0,0],[0,1,0]])
        fixed = np.array([pts+[5,0,4],pts,pts+[1,0,0]])
        def bound(m):
            gap = np.maximum(fixed.min(1)-pts.max(0),pts.min(0)-fixed.max(1)).max(1)
            refine(gap,pts,fixed,m)
            return gap
        self.assertGreater(bound(5)[0],5)
        self.assertLessEqual(bound(6)[0],6)
        self.assertTrue((bound(5)[1:]<=0).all())

    def test_scale(self):
        a=np.zeros((10,7))
        a[0,[0,2]]=0.2
        geom=dict(base=np.eye(4),tool=np.eye(4),scale=[2.4568,2.9672,6.0803])
        result=semantics.translations(a,geom)
        e,aligned=np.array(result["e_mm"]),np.array(result["aligned_mm"])
        np.testing.assert_allclose(e[0],[4.07,0,1.645],atol=.002)
        np.testing.assert_allclose(np.linalg.norm(e,axis=1),np.linalg.norm(aligned,axis=1))
        np.testing.assert_allclose(aligned[:,0],aligned[:,2])
        self.assertTrue(np.isfinite(aligned).all())

    def test_matched_suite(self):
        # Synthetic colour-conditioned output reverses when connectors are swapped.
        def transform(obs):
            return obs
        def infer(obs,noise):
            obj = policy._input_transform(obs)
            action=np.zeros((10,7))
            action[:,1]=obj["sign"]*(.2 if "yellow" in obj["prompt"] else -.2)
            return dict(actions=action)
        policy=SimpleNamespace(infer=infer)
        def read(root,bounds):
            sign=1 if root.name=="yl_br" else -1
            geom=dict(base=np.eye(4).tolist(),tool=np.eye(4).tolist(),scale=[2.,3.,6.])
            return dict(id=root.name,images={}),dict(sign=sign),np.full(8,sign),geom,[0]
        def desc(text,*args):
            return dict(truncated=False,tokens=[len(text)])
        with tempfile.TemporaryDirectory() as tmp, patch.object(semantics,"read_scene",read), \
             patch.object(semantics,"setup",return_value=(policy,transform,None,None,None)), \
             patch.object(semantics,"describe",desc):
            root=Path(tmp)
            for s in semantics.SCENES:
                (root/s).mkdir()
            args=SimpleNamespace(run=root,checkpoint=None,output=root/"test.jsonl")
            semantics.evaluate(args,LANGUAGE,[7,19,41])
            data=json.loads((root/"test.jsonl.summary.json").read_text())
            rows=[json.loads(s) for s in args.output.read_text().splitlines()]
            self.assertEqual(len(rows),720)
            self.assertTrue(all(not r["execution_allowed"] for r in rows))
            self.assertEqual(len({tuple(r["fixed_state"]) for r in rows}),1)
            for stats in data["summary"].values():
                self.assertEqual(stats["swap"]["3"]["both_correct"],3)
                self.assertEqual(stats["repeat_l2"],0)
                self.assertEqual(stats["color_token_changes"],24)
            with self.assertRaises(ValueError):
                semantics.evaluate(args,LANGUAGE,[7])
