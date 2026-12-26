import unittest
import numpy as np
from deployment.local.phase19 import cycle


def observation(i,p):
    return dict(observation_id=str(i),feedback_timestamp=[[0,i]],p=p)


def encode(o):
    return dict(observation_id=o["observation_id"],model_state=np.zeros(8),p=o["p"])


def infer(o,m):
    return dict(request_id=o["observation_id"],values=np.zeros((10,7)))


def adapt(s,a):
    return dict(H=10,steps=[s["p"]+i+1 for i in range(10)],failure=None)


class Loop(unittest.TestCase):
    def test_feedback(self):
        def simulator():
            p = 0
            for i in range(3):
                prefix = yield observation(i,p)
                p = prefix[-1]
        for k in (1,3,5,10):
            trace = cycle(simulator(),encode,infer,adapt,k=k,mode="simulation")
            self.assertEqual(trace[-1]["state"]["p"],2*k)

    def test_replay(self):
        obs = [observation(i,40*i) for i in range(4)]
        trace = cycle(obs,encode,infer,adapt,mode="replay",
                      select=lambda o,r:3,finished=lambda o:o["p"]>=80)
        self.assertEqual(trace[-1]["selected"],[41,42,43])
        with self.assertRaises(ValueError):
            cycle(obs[:1]*2,encode,infer,adapt,mode="replay")
        with self.assertRaises(ValueError):
            cycle(obs,encode,infer,adapt,mode="live")

    def test_reject(self):
        bad = lambda s,a:dict(H=0,steps=[],failure="ik")
        trace = cycle([observation(1,0),observation(2,0)],encode,infer,bad,mode="replay")
        self.assertEqual(len(trace),1)
        self.assertEqual(trace[0]["failure"],"ik")
