"""Causal observation only. No ROS, hardware, commands or authorization path."""
from collections import deque
from statistics import median
from math import isfinite

MODE = "ESTIMATOR_SHADOW_ONLY"
LIMITS = ((2,998),)*5+((0,1000),)
TIMEOUT = 500_000_000


def vector(x):
    return isinstance(x,(list,tuple)) and len(x)==6 and all(type(i) is int for i in x)


def raw_monitor(row, now, bounds, previous, *, phase, start=None, target=None,
                stop=False, controller_ok=True, send_ok=True, speed=None):
    """Diagnostic mirror only. Production supervisor remains authoritative."""
    reasons=[]
    if stop:
        reasons.append("STOP")
    if not controller_ok or not send_ok:
        reasons.append("controller/send failure")
    if phase not in ("static","motion","stopped"):
        reasons.append("phase")
    if not isinstance(row,(list,tuple)) or len(row)!=9 or not vector(row[3:]) or any(
            type(t) is not int or t<0 for t in row[:3]) or type(now) is not int:
        return reasons+["invalid group"]
    seq,first,last,*p=row
    if not first<last<=now or now-first>TIMEOUT:
        reasons.append("age/order")
    if previous:
        if seq!=previous[0]+1:
            reasons.append("sequence")
        if first<=previous[2] or last-previous[2]>TIMEOUT:
            reasons.append("interval")
    if any(not lo<=v<=hi for v,(lo,hi) in zip(p,bounds)):
        reasons.append("limit")
    if phase=="motion":
        if not vector(start) or not vector(target):
            return reasons+["missing reference"]
        for v,a,b in zip(p[:5],start[:5],target[:5]):
            if (b>a and v<a-3) or (b<a and v>a+3):
                reasons.append("reverse")
            if not min(a,b)-5<=v<=max(a,b)+5:
                reasons.append("outside target")
        if abs(p[5]-start[5])>3:
            reasons.append("gripper drift")
    if phase=="stopped" and (not vector(start) or max(abs(a-b) for a,b in zip(p,start))>3):
        reasons.append("after stop")
    if speed is not None:
        if len(speed)!=6 or any(not isfinite(x) or x<0 for x in speed):
            reasons.append("invalid speed reference")
        elif previous and any(abs(v-a)>s*(last-previous[2])/1e9
                              for v,a,s in zip(p,previous[3:],speed)):
            reasons.append("speed reference")
    return sorted(set(reasons))


class Shadow:
    def __init__(self,bounds=LIMITS):
        if len(bounds)!=6 or not all(len(pair)==2 and all(type(x) is int for x in pair)
                and lo<=pair[0]<=pair[1]<=hi for pair,(lo,hi) in zip(bounds,LIMITS)):
            raise ValueError("invalid or widened limits")
        self.bounds=tuple(tuple(b) for b in bounds)
        self.buffer=deque(maxlen=11)
        self.origin=None
        self.previous=None
        self.phase=None
        self.latched=False

    def step(self,row,now,phase="static",**opts):
        reasons=raw_monitor(row,now,self.bounds,self.previous,phase=phase,**opts)
        result=dict(mode=MODE,motion="MOTION_BLOCKED",row=row,phase=phase,
                    reasons=reasons,estimated=None,delay_ms=None,valid=[False]*6,
                    flags=[None]*6,confidence=["unknown"]*6,states=["FEEDBACK_FAULT"]*6)
        if reasons:
            self.latched=True
            self.buffer.clear()
            self.origin=None
            result.update(state="FEEDBACK_FAULT",latched=True)
            return result
        if self.phase!=phase:
            self.buffer.clear()
            self.origin=None
            self.phase=phase
        self.previous=tuple(row)
        self.buffer.append(tuple(row))
        buf=list(self.buffer)
        if len(buf)<5:
            result.update(state="UNCONFIRMED",states=["UNCONFIRMED"]*6,latched=self.latched)
            reasons.append("warmup")
            return result
        columns=list(zip(*(r[3:] for r in buf)))
        est=[median(v[-5:]) for v in columns]
        if len(buf)==11 and self.origin is None:
            self.origin=[median(v) for v in columns]
        states,flags,hampel,mads,trend=[],[],[],[],[]
        for k,v in enumerate(columns):
            center=median(v[-7:])
            mad=median(abs(x-center) for x in v[-7:])
            mads.append(mad)
            # Quantization floor is one Pulse; never replace a sensor sample.
            local=abs(v[-1]-center)>3*max(1.,1.4826*mad)
            hampel.append(local)
            direction=v[-1]-v[-5]
            trend.append(direction)
            static=self.origin is not None and phase!="motion"
            offset=[x-self.origin[k] for x in v[-3:]] if static else []
            flag=local or abs(v[-1]-est[k])>3 or (static and abs(offset[-1])>3)
            flags.append(flag)
            if static and (min(offset)>3 or max(offset)<-3 or abs(est[k]-self.origin[k])>2):
                state="SUSTAINED_DEVIATION"
                self.latched=True
            elif flag:
                state="SUSPECTED_OUTLIER"
            elif (not static or any(abs(x)>3 for x in offset) or
                  max(v[-3:])-min(v[-3:])>3 or abs(direction)>3):
                state="UNCONFIRMED"
            else:
                state="STABLE"
            states.append(state)
            if state!="STABLE":
                reasons.append(f"{k+1 if k<5 else 10}:{state}")
        rank=["STABLE","UNCONFIRMED","SUSPECTED_OUTLIER","SUSTAINED_DEVIATION"]
        valid=[s=="STABLE" and not self.latched for s in states]
        result.update(estimated=est,delay_ms=(row[2]-buf[-3][2])/1e6,
                      flags=flags,hampel=hampel,mad=mads,trend4=trend,states=states,
                      state=max(states,key=rank.index),valid=valid,latched=self.latched,
                      confidence=["supported" if x else "low" for x in valid])
        return result

    def silence(self,now):
        if self.previous is None or now-self.previous[2]>TIMEOUT or now<self.previous[2]:
            return self.step(None,now,phase=self.phase or "static")
        return None
