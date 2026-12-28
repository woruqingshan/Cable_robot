"""Stream a private I6 archive on stdout. No Git writes or motion scripts."""
from hashlib import sha256
import io
import json
import os
from pathlib import Path
import subprocess
import sys
import tarfile


def digest(f):
    h = sha256()
    for block in iter(lambda:f.read(1024*1024),b""):
        h.update(block)
    return h.hexdigest()


def collect(base, out):
    base = base.resolve()
    repo = base/"Cable_robot"
    evidence = base/"data/experiments/I6_SDiS"
    public = Path("docs/real_operation/experiments/phase16i6_20261225")
    def git(*args):
        return subprocess.check_output(["git","--no-optional-locks","-C",str(repo),*args],timeout=60)
    def snapshot():
        return {"head":git("rev-parse","HEAD"),
                "status":git("status","-sb","-uall"),
                "staged.patch":git("diff","--cached","--binary","--no-ext-diff"),
                "unstaged.patch":git("diff","--binary","--no-ext-diff"),
                "untracked":git("ls-files","--others","--exclude-standard","-z")}
    before = snapshot()
    paths = {repo/os.fsdecode(p) for p in before["untracked"].split(b"\0") if p}
    paths.update(repo/p for p in ["deployment/local/phase1_batch.py","deployment/local/jet",
        "deployment/local/jet_teach.py","deployment/local/tests/test_phase16i6.py"])
    paths.update((repo/"deployment/local").glob("phase16i6*"))
    for root in (repo/public,evidence):
        paths.update(root.rglob("*"))
    manifest = {}
    skipped = []
    with tarfile.open(fileobj=out,mode="w|gz",dereference=True) as archive:
        def add(name,content):
            info = tarfile.TarInfo(name)
            info.size = len(content)
            info.mode = 0o600
            archive.addfile(info,io.BytesIO(content))
            manifest[name] = [len(content),sha256(content).hexdigest()]
        for k,v in before.items():
            add("metadata/"+k,v)
        for p in sorted(paths):
            name = str(p.relative_to(base))
            if p.is_symlink() or p.resolve()!=p.absolute() or not p.is_file():
                if not p.is_dir() or p.is_symlink():
                    skipped.append(name)
                continue
            with p.open("rb") as f:
                manifest[name] = [os.fstat(f.fileno()).st_size,digest(f)]
            archive.add(p,arcname=name,recursive=False)
        if before!=snapshot():
            raise RuntimeError("worktree changed while reading")
        add("inventory.json",json.dumps(dict(files=manifest,skipped=skipped,
            evidence_present=evidence.is_dir()),indent=2).encode())


def verify(path):
    actual = {}
    with tarfile.open(path,"r:gz") as archive:
        for item in archive:
            if not item.isfile() or item.name in actual:
                raise ValueError(item.name)
            f = archive.extractfile(item)
            if item.name=="inventory.json":
                report = json.load(f)
            else:
                actual[item.name] = [item.size,digest(f)]
    if actual!=report["files"]:
        raise ValueError("archive verification failed")
    print("Verified files:",len(actual),"skipped:",report["skipped"])
    print("I6 private files:",sum(k.startswith("data/experiments/I6_SDiS/") for k in actual))
    with path.open("rb") as f:
        print(digest(f),path)


if __name__=="__main__":
    if len(sys.argv)==1:
        collect(Path.home()/"zsy_projects",sys.stdout.buffer)
    else:
        verify(Path(sys.argv[1]))
