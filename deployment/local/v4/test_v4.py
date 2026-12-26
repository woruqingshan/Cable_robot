import unittest
import os
import json
from pathlib import Path
from .common import replay,pilot,np,OUT
from .episode import chunks,vector,frame,split,training_row
from .splits import gain,rho


class Test(unittest.TestCase):
    def test_tie(self):
        self.assertAlmostEqual(gain(np.ones(5),np.arange(5),2),0)
        self.assertTrue(np.isnan(rho(np.ones(5),np.arange(5))))

    def test_original(self):
        h=np.array([r['H'] for r in pilot()])
        self.assertAlmostEqual(rho(h[:,:2].mean(1),h[:,2:].mean(1)),.780859712)
        self.assertEqual(len((OUT/"splits/metrics.csv").read_text().splitlines()),256)

    def test_archive(self):
        replay.init()
        meta=json.loads((Path(os.environ["HISTDIR"])/"d1/meta.json").read_text())
        converted=[]
        for i,m in enumerate(meta):
            r=frame(m,replay.tr,episode=1,index=i,stage="inspect",model="nominal",
                    images=m,max_skew=.1)
            self.assertEqual([len(vector(r,k)) for k in ("joint","cartesian","hybrid")],[6,7,12])
            self.assertIsNone(r["tcp_pose"])
            converted.append(r)
        self.assertFalse(list(chunks(converted,1,max_delay_ns=100000000)))

    def test_demo(self):
        rows=[dict(episode_id=1,observation_id=str(i),frame_index=i,timestamp=i*100,action_timestamp=i*100+1,
                   terminal=i==11,executed_action=[.1]*6) for i in range(12)]
        self.assertEqual(len(list(chunks(rows,max_delay_ns=20))),3)
        self.assertFalse(list(chunks(rows,max_delay_ns=0)))
        rows[-1]["episode_id"]=2
        with self.assertRaises(ValueError):
            list(chunks(rows,max_delay_ns=20))
        self.assertEqual(split("group"),split("group"))
