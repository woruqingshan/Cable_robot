"""Read-only tests for the optional rear display assembly."""
from hashlib import sha256
import io
import json
import os
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

import numpy as np
import yaml

from . import clearance, settings
from .. import vla_experiment as cli


class Profiles(unittest.TestCase):
    def test_default_and_wrong_model(self):
        raw = np.zeros((7346*3, 3))
        self.assertIs(clearance.black_shell(raw, "stock"), raw)
        with self.assertRaisesRegex(ValueError, "verified black shell"):
            clearance.black_shell(raw, "no-screen")
        with self.assertRaisesRegex(ValueError, "unknown chassis"):
            clearance.black_shell(raw, "invalid")

    def test_known_order_only(self):
        raw = np.arange(7346*9, dtype=float).reshape(-1, 3)
        digest = sha256(raw.astype("<f4").tobytes()).hexdigest()
        with patch.object(clearance, "_BLACK_VERTICES_SHA256", digest):
            keep = clearance.black_shell(raw, "no-screen")
            np.testing.assert_array_equal(keep, raw[:5533*3])
            with self.assertRaises(ValueError):
                clearance.black_shell(raw[::-1], "no-screen")

    def test_config_local_only(self):
        with TemporaryDirectory() as tmp:
            path = Path(tmp)/"test.yaml"
            c = settings.load()
            c["workspace"]["chassis_margin_mm"] = 5
            path.write_text(yaml.safe_dump(c))
            args = ["jet", "config", "--strict-h3", "--config", str(path),
                    "--chassis-profile", "no-screen"]
            with patch.object(cli, "HOME", Path(tmp)), patch("sys.argv", args), \
                    patch("sys.stdout", new_callable=io.StringIO) as out:
                with patch("os.umask"):
                    cli.main()
                self.assertIn("Requested local chassis profile no-screen", out.getvalue())
            self.assertEqual(settings.load(path), c)

    def test_summary_records_loaded_geometry(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            evidence = dict(chassis_profile="no-screen", triangles={"back_shell_black_link":5533})
            (root/"chassis.json").write_text(json.dumps(evidence))
            with patch("builtins.print"):
                cli.report(root)
            result = json.loads((root/"summary.json").read_text())
            self.assertEqual(result["triangles"], evidence["triangles"])
            self.assertEqual(result["chassis_profile"], "no-screen")

    @unittest.skipUnless(os.environ.get("JET_BLACK_SHELL_STL"), "optional local visual STL")
    def test_vendor_mesh(self):
        buf = Path(os.environ["JET_BLACK_SHELL_STL"]).read_bytes()
        faces = np.frombuffer(buf, dtype=[("n","<f4",3),("v","<f4",(3,3)),("attr","<u2")], offset=84)
        data = faces["v"].reshape(-1,3).astype(float)
        keep = clearance.black_shell(data, "no-screen")
        self.assertEqual(len(keep), 5533*3)
        self.assertAlmostEqual(keep[:,2].max()*1000, 86.328, places=2)
        self.assertAlmostEqual(data[:,2].max()*1000, 158.005, places=2)
        # No connected component is cut at the boundary.
        self.assertTrue(set(map(tuple, keep)).isdisjoint(map(tuple, data[len(keep):])))
