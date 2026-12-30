import unittest
import numpy as np
from deployment.local.e6 import settings as cfg
from deployment.local.e6.inputs import state,workspace,inverse_step


class SettingsTest(unittest.TestCase):
    def test_contract(self):
        c=cfg.validate(cfg.load())
        pose=np.eye(4)
        ref=dict(reference_pose=pose.tolist(),reference_frame="base_link",reference_source="unit",reference_timestamp=1)
        b=np.array([[-1.]*8,[1.]*8])
        pose[0,3]=.05
        x,m=cfg.convert(c,pose,ref,b,489)
        np.testing.assert_allclose(x,state(workspace(pose,np.array([[-.1]*3,[.1]*3]),b[:,:3])))
        dx,_=inverse_step(pose,x[:3],np.eye(3),np.asarray(m["base"]),np.asarray(m["tool"]),m["scale"])
        np.testing.assert_allclose(dx,pose[:3,3])
        c["action"]["gripper_mode"]="binary"
        with self.assertRaises(ValueError):
            cfg.validate(c)
        c["gripper"].update(calibrated=True,closed_pulse=550,open_pulse=500,closed_gap_mm=10,open_gap_mm=30)
        cfg.validate(c)
        np.testing.assert_allclose(cfg.fingers(c["gripper"],525),[.02,-.02])
        self.assertEqual(cfg.grip_target(c,-1),500)
        self.assertEqual(cfg.grip_target(c,1),550)
        self.assertIsNone(cfg.grip_target(c,0))
        for h in (1,3,10):
            c["action"]["execution_horizon"]=h
            cfg.validate(c)
        for h in (0,11,True,2.5):
            c["action"]["execution_horizon"]=h
            with self.assertRaises(ValueError):
                cfg.validate(c)
