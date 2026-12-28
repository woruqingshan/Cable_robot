from pathlib import Path
import subprocess
import tarfile
import tempfile
import unittest
from deployment.local.i6_capture import collect,verify


class TestCapture(unittest.TestCase):
    def test_private_copy(self):
        with tempfile.TemporaryDirectory() as d:
            b=Path(d)
            r=b/'Cable_robot'
            r.mkdir()
            def git(*args):
                subprocess.run(['git','-C',str(r),*args],check=True)
            git('init','-q')
            (r/'file').write_text('a')
            git('add','.')
            git('-c','user.name=Fixture','-c','user.email=test@example.org','commit','-qm','test')
            (r/'file').write_text('b')
            git('add','.')
            (r/'file').write_text('c')
            (r/'untracked').write_bytes(b'abc')
            e=b/'data/experiments/I6_SDiS'
            e.mkdir(parents=True)
            (e/'test').write_bytes(b'abc')
            (e/'link').symlink_to(r/'file')
            out=b/'archive.tgz'
            with out.open('wb') as f:
                collect(b,f)
            verify(out)
            with tarfile.open(out) as a:
                for k in ['staged','unstaged']:
                    self.assertGreater(a.getmember("metadata/"+k+".patch").size,0)
                self.assertEqual(a.extractfile('Cable_robot/untracked').read(),b'abc')
                self.assertEqual(a.extractfile('data/experiments/I6_SDiS/test').read(),b'abc')
                self.assertNotIn('data/experiments/I6_SDiS/link',a.getnames())
            self.assertEqual((r/'file').read_text(),'c')
