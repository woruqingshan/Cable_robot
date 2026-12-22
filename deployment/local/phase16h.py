"""Fit a plateau-ramp-plateau to raw, per-servo response times."""
import json
import sys
from pathlib import Path
import numpy as np


def fit(folder):
    events = list(map(json.loads, (folder/'events.jsonl').open()))
    get = lambda k: next(e for e in events if e['event']==k)
    intent = get('dispatch_intent')
    j, target = next(iter(intent['command'].items()))
    j = int(j)
    start = intent['measured_start'][j-1]
    duration = intent['duration']
    sent = get('published')['sent_ns']
    t, x = np.array([[(p['responses'][j-1][2]-sent)*1e-9, p['row'][j+2]]
                     for p in map(json.loads,(folder/'sync.jsonl').open())
                     if p['kind']=='pulse']).T
    sel = (t>=-1)&(t<=duration+2)
    t,x = t[sel],x[sel]
    y = np.sign(target-start)*(x-start)
    mid = (t>=duration/2)&(t<=duration)
    rate = np.polyfit(t[mid],y[mid],1)[0]
    best = (np.inf,)
    for a in np.arange(0,duration*.65,.05):
        for b in np.arange(duration*.7,duration+1,.05):
            if b-a<.5:
                continue
            z = np.clip(t-a,0,b-a)
            slope,c = np.polyfit(z,y,1)
            best = min(best,(np.mean(abs(y-slope*z-c)),a,b,slope))
    err,a,b,slope = best
    online = (get('settled')['mono_ns']-sent)*1e-9
    late = np.median(x[t>online][-5:])
    return dict(joint=j, sent_ns=sent, duration=duration, start=start, target=target,
                delta=target-start, actual=late-start, late=late, error=abs(target-late),
                first=t[(t>=0)&(x!=start)][0], mid_speed=rate, fit_start=a, fit_end=b,
                fit_duration=b-a, fit_speed=slope, mae=err, online_s=online,
                equivalent_lag=abs(target-late)*duration/abs(target-start))


if __name__=='__main__':
    print(json.dumps([fit(Path(p)) for p in sys.argv[1:]],indent=2,allow_nan=False))
