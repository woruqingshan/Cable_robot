import unittest
import numpy as np
from deployment.local.phase20 import configurations, metrics, plan, goals, associations


class Linear:
    limits = np.tile([-1.,1.],(5,1))
    a = property(lambda self:self)
    ik = property(lambda self:self)

    def q(self,p):
        return np.asarray(p)*.001

    def tcp(self,q):
        T = np.eye(4)
        T[:3,3]=q[:3]
        return T

    def fk(self,p):
        return self.tcp(self.q(p))


class Planning(unittest.TestCase):
    def test_metrics(self):
        m = metrics(Linear(),np.zeros(5),[1,0,0])
        np.testing.assert_allclose([m['M1'],m['M2'],m['M3']],[.5,1,1])
        self.assertEqual(associations([dict(m,probe=8,holdout=9)]*3)["probe"],None)

    def test_sampling(self):
        def draw():
            return configurations(Linear(),np.zeros(5,dtype=int),50,26)
        np.testing.assert_array_equal(draw(),draw())
        self.assertEqual(len(set(map(tuple,draw()))),50)

    def test_fixed_reference(self):
        a = np.zeros((10,7))
        a[:,0] = .1
        T = goals(np.eye(4),a)
        self.assertAlmostEqual(T[-1][0,3],.05)
        self.assertAlmostEqual(T[0][0,3],.005)
        with self.assertRaises(ValueError):
            plan(Linear(),np.zeros(5),T,"unknown")
