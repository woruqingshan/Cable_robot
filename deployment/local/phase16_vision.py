"""Read-only RGB-D measurement for the fixed Dec 19 overhead layout."""
import cv2 as cv
import numpy as np

GRID = np.zeros((54, 3), np.float32)
GRID[:, :2] = np.mgrid[0:6, 0:9].T.reshape(-1, 2)*24
CENTER = np.array([255., 127., 1.])


def xyz(uv, z, k, d):
    a = cv.undistortPoints(np.asarray(uv, float).reshape(-1, 1, 2), k, d).reshape(-1, 2)
    return np.column_stack([a, np.ones(len(a))])*np.asarray(z).reshape(-1, 1)


def board(gray, depth, k, d):
    ok, c = cv.findChessboardCorners(gray, (6, 9), cv.CALIB_CB_FAST_CHECK | cv.CALIB_CB_ADAPTIVE_THRESH)
    if not ok:
        return None
    c = cv.cornerSubPix(gray,c,(4,4),(-1,-1),(3,30,.01)).reshape(-1,2)
    if c[0,1] > c[-1,1]:
        c = c[::-1].copy()
    ok,r,t = cv.solvePnP(GRID,c,k,d)
    if not ok:
        return None
    err = cv.projectPoints(GRID,r,t,k,d)[0].reshape(-1,2)-c
    result = dict(center=c.mean(0).tolist(), rvec=r.ravel().tolist(), t_mm=t.ravel().tolist(),
                  rms_px=float(np.sqrt(np.mean((err**2).sum(1)))),corners=c.tolist())
    if depth is not None:
        x,y = np.rint(c).astype(int).T
        z = depth[y,x]
        p = xyz(c,z,k,d).reshape(9,6,3)
        p[z.reshape(9,6)==0] = np.nan
        lengths = np.concatenate([np.linalg.norm(np.diff(p,axis=i),axis=2).ravel() for i in (0,1)])
        if np.isfinite(lengths).sum()>=80:
            result["pitch_mm"] = float(np.nanmedian(lengths))
    return result


class Tracker:
    def __init__(self, layout="original", *, g4=False, offset=(0, 0)):
        if layout not in ("original","reboot","pilot"):
            raise ValueError("unknown housing layout")
        self.center = np.array([264.,125.,1.]) if layout=="reboot" else CENTER
        self.reboot = layout=="reboot"
        self.pilot = layout == "pilot"
        self.g4 = g4 and self.pilot
        if self.pilot:
            self.center = np.array([290.,133.,1.] if self.g4 else [290.,149.,1.])
        self.offset = np.array(offset, dtype=int)
        if self.g4:
            self.center[:2] += self.offset
        self.prev = self.pts = self.orig = None

    def track(self, gray, depth, k, d):
        self.reason = None
        if self.prev is None:
            mask = np.zeros_like(gray)
            roi = ([[229,150],[246,83],[286,90],[285,140],[263,157]] if self.reboot else
                   [[220,155],[241,94],[275,103],[270,155],[249,166]])
            if self.pilot:
                roi = [[262,164],[276,142],[279,115],[310,124],[309,160],[283,177]]
            if self.g4:
                roi = [[260,159],[274,135],[278,109],[309,118],[307,151],[285,170]]
            if self.g4:
                roi = np.array(roi) + self.offset
            cv.fillConvexPoly(mask,np.int32(roi),255)
            patch = gray[98:132,254:274] if self.reboot else gray[110:146,245:265]
            if self.pilot:
                dx, dy = self.offset
                patch = gray[120+dy:139+dy,282+dx:302+dx] if self.g4 else gray[132:151,283:303]
            if (patch>135).mean()<.65:
                self.reason = "init_patch"
                return None # logged
            self.pts = cv.goodFeaturesToTrack(gray,36 if self.g4 else 18,.02,4 if self.g4 else 6,mask=mask,blockSize=5)
            if self.pts is None or len(self.pts)<10:
                self.reason = "features"
                return None # logged
            self.orig = self.pts.copy()
            self.prev = gray
        kw = dict(winSize=(13,13),maxLevel=2)
        q,a,_ = cv.calcOpticalFlowPyrLK(self.prev,gray,self.pts,None,**kw)
        b,f,_ = cv.calcOpticalFlowPyrLK(gray,self.prev,q,None,**kw)
        ok = (a.ravel()>0)&(f.ravel()>0)&(np.linalg.norm(b-self.pts,axis=2).ravel()<.5)
        if ok.sum()<9:
            self.reason = "forward_backward"
            return None # logged
        m,sel = cv.estimateAffinePartial2D(self.orig[ok],q[ok],ransacReprojThreshold=.9)
        if m is None or sel.sum()<9 or sel.mean()<.65 or not .7<np.linalg.norm(m[0,:2])<1.4:
            self.reason = "affine"
            return None # logged
        uv = m@self.center
        x,y = np.rint(uv).astype(int)
        if not (10<x<630 and 10<y<350 and (gray[y-9:y+9,x-8:x+8]>130).mean()>.6):
            self.reason = "anchor_patch"
            return None # logged
        # Direct matching near the static reference avoids accumulation of subpixel noise.
        if np.linalg.norm(uv-self.center[:2])>3 and (not self.g4 or np.median(np.linalg.norm((q-self.pts)[ok],axis=2))>4):
            self.prev, self.pts = gray, q
        result = dict(uv=uv.tolist(),inliers=int(sel.sum()),points=q[ok][sel.ravel()>0,0].tolist(),
                      angle=float(np.degrees(np.arctan2(m[1,0],m[0,0]))))
        if depth is not None:
            z = depth[y-8:y+9,x-7:x+8]
            good = z[z>0]
            result["depth_valid"] = len(good)/z.size
            if len(good)>.75*z.size and np.ptp(np.percentile(good,[10,90]))<20:
                result["xyz"] = xyz(uv,np.median(good),k,d)[0].tolist()
        return result


def visual_checkpoint():
    """Read-only optical availability check between supervised E strokes."""
    import json
    import time
    from urllib.request import urlopen

    with urlopen("http://127.0.0.1:8767/status.json", timeout=.25) as reply:
        s = json.load(reply)
    now = time.monotonic_ns()
    f = s.get("frame") or {}
    point = f.get("point") or {}
    grid = s.get("grid") or {}
    center = [370.55,206.37]
    if s.get("layout") == "pilot":
        center = [363.76,286.74] if s.get("g4") and s.get("offset") in ([-33,46],[-10,48],[-13,56]) else [358.44,265.]
        if not (0 <= now-s.get("grid_t",0) < 1e9
                and abs(grid.get("pitch_mm",0)-24) < 1
                and abs(f["stamp"]-f["depth_stamp"]) <= 50_000_000):
            raise ValueError("missing pilot scale or unsynchronized depth")
    if not (s.get("pulse") and 0 <= now-s["pulse"][2] < 500_000_000
            and 0 <= now-f.get("t",0) < 500_000_000
            and s.get("commands",0) is None
            and now-s["begin"] < (s["seconds"]-12)*1e9
            and point.get("xyz") and point.get("inliers",0)>=9
            and grid.get("rms_px",10)<.5
            and np.linalg.norm(np.subtract(grid["center"],center))<2):
        raise ValueError("missing or stale dynamic optical reference")
    return dict(layout=s.get("layout"),t=f["t"],uv=point["uv"],xyz=point["xyz"],
                grid=grid["center"],inliers=point["inliers"],errors=s["errors"])


def ready_optics(read=visual_checkpoint, *, timeout=2.0):
    """Before planning only. Require three distinct consecutive valid samples."""
    import time
    deadline = time.monotonic() + timeout
    last, count, gaps = -1, 0, 0
    while time.monotonic() < deadline:
        try:
            sample = read()
        except ValueError as exc:
            if str(exc) not in ("missing or stale dynamic optical reference", "no fresh tag"):
                raise
            count = 0
            gaps += 1
        else:
            if sample["t"] > last:
                last = sample["t"]
                count += 1
                if count == 3 and time.monotonic() < deadline:
                    return dict(sample, startup_gaps=gaps)
        time.sleep(.05)
    raise ValueError("optical readiness timeout")
