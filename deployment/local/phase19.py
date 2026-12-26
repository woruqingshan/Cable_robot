"""Offline observation scheduler. No hardware executor or network calls."""
import numpy as np


def cycle(observations, encode, infer, retarget, *, mode, k=1, select=None,
          finished=lambda obs: False):
    """Replay follows recorded observations. Simulation sends prefix to generator."""
    if mode not in ("replay","simulation") or k not in (1,3,5,10):
        raise ValueError("offline mode and fixed K required")
    stream = iter(observations)
    obs = next(stream,None)
    trace, seen = [], set()
    previous = -np.inf
    while obs is not None:
        if finished(obs):
            break
        oid = obs["observation_id"]
        stamp = obs["feedback_timestamp"][-1][1]
        if oid in seen or stamp <= previous:
            raise ValueError("duplicate observation or non-increasing receive time")
        seen.add(oid)
        previous = stamp
        state = encode(obs)
        if state["observation_id"] != oid:
            raise ValueError("state mismatch")
        response = infer(obs,state["model_state"])
        if response["request_id"] != oid:
            raise ValueError("response mismatch")
        a = np.asarray(response["values"])
        if a.shape != (10,7) or not np.isfinite(a).all():
            raise ValueError("invalid chunk")
        plan = retarget(state,a)
        n = min(k,plan["H"]) if select is None else select(obs,plan)
        if not 0 <= n <= min(10,plan["H"]):
            raise ValueError("invalid prefix")
        prefix = plan["steps"][:n]
        trace.append(dict(observation_id=oid,receive_ns=stamp,mode=mode,
                          state=state,actions=a,selected=prefix,failure=plan["failure"]))
        if not prefix:
            break
        if mode=="simulation":
            try:
                obs = stream.send(prefix)
            except StopIteration:
                break
        else:
            obs = next(stream,None)
    return trace
