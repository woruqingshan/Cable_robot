"""Deterministic counterexamples; no hardware connection or control objects."""
from deployment.local.feedback_estimator import Shadow


def run():
    reports=[]
    for label,signal,expected,deadline in [
        ("spike",[6,0,0,0],"SUSPECTED_OUTLIER",0),
        ("burst",[5,5,5,0],"SUSTAINED_DEVIATION",2),
        ("slow drift",[1,1,2,2,3,3,4,4,4],"SUSTAINED_DEVIATION",8),
        ("step",[9]*6,"SUSTAINED_DEVIATION",2),
        ("reverse",[-4],"reverse",0),
        ("limit",[499],"limit",0),
        ("expired",[0],"age/order",0),
        ("gap",[0],"sequence",0),
        ("duplicate",[0],"sequence",0),
        ("after stop",[5],"after stop",0),
        ("time reverse",[0],"interval",0),
        ("outside",[19],"outside target",0),
        ("controller",[0],"controller/send failure",0),
        ("send",[0],"controller/send failure",0),
        ("stop",[0],"STOP",0),
        ("missing",[0],"invalid group",0),
        ("silence",[0],"invalid group",0),
    ]:
        shadow=Shadow()
        start=[500]*6
        def row(i,delta):
            return [i,i*100000000,i*100000000+18000000,500,500,500+delta,500,500,500]
        for i in range(15):
            base=row(i,0)
            before=shadow.step(base,base[2])
        assert before["state"]=="STABLE"
        detected=None
        evidence=[]
        for k,delta in enumerate(signal):
            sample=row(15+k,delta)
            now=sample[2]
            args={}
            if label=="expired":
                now+=500000001
            if label in ("gap","duplicate"):
                sample[0]+=1 if label=="gap" else -1
            if label=="time reverse":
                sample[1]=base[2]-1
            if label in ("reverse","outside"):
                args=dict(phase="motion",start=start,target=row(0,12)[3:])
            if label=="after stop":
                args=dict(phase="stopped",start=start)
            if label in ("controller","send"):
                args[label+"_ok"]=False
            if label=="stop":
                args["stop"]=True
            if label in ("missing","silence"):
                sample=None
            original=sample.copy() if sample else None
            out=shadow.silence(base[2]+500000001) if label=="silence" else shadow.step(sample,now,**args)
            assert out["motion"]=="MOTION_BLOCKED" and out["row"]==original
            evidence.append([original,out["state"],out["reasons"]])
            if detected is None and (expected==out["state"] or expected in out["reasons"]):
                detected=k
        assert detected is not None and detected<=deadline,label
        reports.append(dict(case=label,expected=expected,deadline_frames=deadline,detected=detected,
                            elapsed_ms=detected*100,trace=evidence))
    return reports
