import ast
from dataclasses import dataclass
import logging
import os
from pathlib import Path
from types import SimpleNamespace
import unittest
import numpy as np
from scipy.spatial.transform import Rotation
from .inputs import mapping, relative, inverse_step, workspace, conditions, noise
from .run import configure, describe, sha256


class Tests(unittest.TestCase):
    def test_config(self):
        @dataclass(frozen=True)
        class Model:
            pi05: bool=True
            discrete_state_input: bool=False
            action_horizon: int=10
        @dataclass(frozen=True)
        class Config:
            model: Model
            data: object
        a = Config(Model(),SimpleNamespace(extra_delta_transform=False))
        b = configure(a,True)
        self.assertTrue(b.model.discrete_state_input)
        self.assertFalse(a.model.discrete_state_input)
        self.assertIs(a.data,b.data)

    def test_spatial_roundtrip(self):
        poses = np.repeat(np.eye(4)[None],3,axis=0)
        T,B,U = poses
        for j,A in enumerate(poses):
            A[:3,:3] = Rotation.from_euler("zy",[.2*j,.3]).as_matrix()
            A[:3,3] = [.01,.02,.03]
        for scale in (1.,np.array([.5,2.,3.])):
            start = mapping(T,B,U,scale)
            for axis in [np.zeros(3),*np.eye(3)]:
                dp = .04*axis
                Q = Rotation.from_rotvec(axis*.2).as_matrix()
                v,W = inverse_step(T,dp,Q,B,U,scale)
                t = T.copy()
                t[:3,3] += v
                t[:3,:3] = W@T[:3,:3]
                result = mapping(t,B,U,scale)
                np.testing.assert_allclose(result[:3,3],start[:3,3]+dp,atol=1e-12)
                np.testing.assert_allclose(result[:3,:3],Q@start[:3,:3],atol=1e-12)

    def test_reference(self):
        a,b = np.eye(4),np.eye(4)
        a[:3,3] = .1
        b[:3,:3] = Rotation.from_rotvec([.1,.2,.3]).as_matrix()
        np.testing.assert_allclose(mapping(a,*relative(a,b,np.eye(3))),b)
        np.testing.assert_allclose(workspace(a,[[0]*3,[.2]*3],[[-1]*3,[1]*3]),np.eye(4))

    def test_groups(self):
        self.assertEqual(sha256(noise(7)).hexdigest(),"06c0175d4cd02ff4749f9d56db38cf6c1b0d6a841dbd29f8db3e54a93194ca04")
        for stage,n in [("pilot",11),("mapping",9),("scan",48)]:
            rows = list(conditions(stage,[np.eye(4)]*3,0,np.array([[-1]*8,[1]*8])))
            self.assertEqual(len(rows),n)
            self.assertTrue(all(x.shape==(8,) for _,_,x in rows))

    @unittest.skipUnless(os.getenv("RLT"),"supply pinned RLT for text-path test")
    def test_text(self):
        # Execute the pinned formatting method with a character spy, NOT SentencePiece IDs.
        tree = ast.parse((Path(os.environ["RLT"])/"src/openpi/models/tokenizer.py").read_text())
        cls = next(n for n in tree.body if getattr(n,"name","")=="PaligemmaTokenizer")
        method = next(n for n in cls.body if getattr(n,"name","")=="tokenize")
        ns = dict(np=np,logging=logging)
        exec("from __future__ import annotations\n"+ast.unparse(method),ns)
        spy = SimpleNamespace(encode=lambda s,add_bos=False:[1]*add_bos+list(map(ord,s)))
        obj = SimpleNamespace(_tokenizer=spy,_max_len=200)
        for enabled in [True,False]:
            texts = []
            for v in [-2,0,1]:
                x = np.full(8,v)
                ids,mask = ns["tokenize"](obj,"go_up",x if enabled else None)
                r = describe("go_up",x,dict(state=x,tokenized_prompt=ids,tokenized_prompt_mask=mask),spy,enabled)
                texts.append(r["text"])
                self.assertEqual(r["bins"][0],{-2:-1,0:128,1:255}[v])
            self.assertEqual(len(set(texts)),3 if enabled else 1)
        obj._max_len = 8
        ids,mask = ns["tokenize"](obj,"go_up",x)
        self.assertTrue(describe("go_up",x,dict(state=x,tokenized_prompt=ids,tokenized_prompt_mask=mask),spy,True)["truncated"])
