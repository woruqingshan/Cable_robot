import unittest
import numpy as np
from deployment.local.phase18e import encode_state, experiment_groups, evaluate_groups


class Fixture:
    def q(self,p):
        return np.zeros(5)

    def fk(self,p):
        return np.eye(4)


class StateTest(unittest.TestCase):
    def setUp(self):
        self.row = dict(observation_id='first',joint_pulse=[500]*6,joint_rad=[0]*5,
                        gripper_state=dict(position=.2,unit="rad"),
                        synchronization_quality=dict(status="paired",wrist_receive_monotonic_s=1.,
                                                     environment_receive_monotonic_s=1.01),
                        feedback_timestamp=[[0,10**9]]*6)

    def test_contract(self):
        s = encode_state(self.row,Fixture())
        np.testing.assert_array_equal(s["model_state"],np.zeros(8))
        self.assertFalse(s["normalized"])
        with self.assertRaises(ValueError):
            encode_state(self.row,Fixture(),mode="libero_proxy")
        self.row['joint_rad'][0] = .2
        with self.assertRaises(ValueError):
            encode_state(self.row,Fixture())

    def test_skew(self):
        with self.assertRaises(ValueError):
            encode_state(self.row,Fixture(),max_skew=.002)

    def test_layers(self):
        s = encode_state(self.row,Fixture(),mode="diagnostic")
        groups = experiment_groups(s,dict(s,observation_id='second'))
        result = evaluate_groups(groups,lambda x,z:(z,z[:,:7]+x[0],0),
                                 lambda a:float(a.sum()),np.zeros((10,32)))
        self.assertEqual(result['S2']['raw']['chunk'],0)
        self.assertGreater(result['S2']['decoded']['chunk'],0)
        self.assertEqual(result['S6']['adapted'],0)
