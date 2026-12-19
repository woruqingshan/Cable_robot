import numpy as np
import pytest

from deployment.local.analyze_phase12_drift import rig
from deployment.local.phase15_suite import (proposal, catalog, paired, preview_suite,
    check_review, validate_tube, guard_controller, monitored_plan)


def test_catalog():
    c = catalog()
    assert len(c) == 72 and len(proposal()) == 28
    assert all(k in c for k in proposal())
    assert [c[k]["steps"] for k in ("S2", "S3", "S1")] == [4, 2, 10]
    assert all(c[k]["sampling"] == "shared20" and c[k]["total_s"] == 8
               for k in ("P3", "S1", "S2", "S3"))
    assert c["D4/4"]["deg"] == 10 and c["D5/4"]["mode"] == "position_only"


@pytest.mark.parametrize("names,rate", [([],22), (["S1","P2"],22),
                          (["P2","P2"],22), (["P1"],22), (["P2"],23)])
def test_unreviewed_schedules(names, rate):
    with pytest.raises(ValueError):
        preview_suite(rig(), None, dict(suite=names,rate=rate))


def test_recovery_and_scope():
    tr = rig()
    p = np.array([513,764,15,216,501,505])
    region = dict(xyz_mm=[[99,157],[-23,34],[149,205]],
                  arm_pulse=[[445,578],[690,840],[7,115],[144,290],[435,568]])
    paths, cases = preview_suite(tr, p, dict(rate=22,suite=["P2"],region=region))
    assert list(paths) == ["P2","return/P2"]
    row = paths["P2"][0]
    assert cases["return/P2"]["desired"] == tr.fk(p).tolist()
    assert cases["return/P2"]["initial"][:5] == row["pulse"]
    assert paired(p, p, tr) and not paired(p, p+6, tr)
    validate_tube(tr, p, row, row)
    with pytest.raises(ValueError):
        validate_tube(tr, p+13, row, row)
    with pytest.raises(ValueError):
        check_review(tr,[dict(row,duration_s=2)],[row])
    with pytest.raises(ValueError):
        check_review(tr,[dict(row,pulse=[500]*5)],[row])
    with pytest.raises(ValueError):
        preview_suite(tr,p,dict(rate=22,suite=["P2"],region=dict(region,xyz_mm=[[0,1]]*3)))


def test_missing_controller_and_failed_ik():
    with pytest.raises(FileNotFoundError):
        guard_controller(["-1"])
    def fail():
        raise ValueError("infeasible")
    class Passive:
        def next(self):
            pass
    with pytest.raises(ValueError,match="infeasible"):
        monitored_plan(fail,Passive(),lambda:None)

@pytest.mark.parametrize("values,ok", [
    ([239,240,238,241,238]+[239,239,238,239,239], True),
    ([239,240,238,241,238]+[239,240,238,241,238], False),
    ([239,240,238,241,238]+[244]*5, False),
    ([216,216,216,213,216]+[216]*5, True),
    ([216]*4+[220]+[216]*6, True),
    ([216,216,216,213,213], False),
    ([216,216,216,210,216], False),
    ([216,216,216,213,216]+[217,217,217,214,217], False),
    ([216,216,216,213,216]+[219]*5, False),
    ([216,216,216,213,216]+[216]*4, False),
])
def test_fresh_guard(values,ok):
    from deployment.local.phase15_suite import collect_suite_start
    history = []
    class Fake:
        def sample(self,last,log):
            if not values:
                raise TimeoutError()
            return np.array([512,764,15,values.pop(0),501,505]), last+1
    def run():
        return collect_suite_start(Fake(),lambda event,**kw:history.append(event),lambda:None)
    if ok:
        p, _ = run()
        assert not values and p[3] in (216,239) and history==["start_recheck"]
    else:
        with pytest.raises((ValueError,TimeoutError)):
            run()
