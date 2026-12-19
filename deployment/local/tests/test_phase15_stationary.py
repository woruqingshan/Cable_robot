import numpy as np
import pytest

from deployment.local.phase15_feedback import Stream
from deployment.local.phase15_stationary import stationary_report


def test_isolated_noise_does_not_rewrite_raw_values():
    p = np.full((600, 6), 500)
    p[[13, 14], 0] += [2, -2]
    p[[25, 100], 3] += [5, -4]
    original = p.copy()
    stats = stationary_report(p)
    assert stats["isolated"] == [0, 0, 0, 2, 0, 0]
    assert stats["adjacent_gt3"] == [1, 0, 0, 4, 0, 0]
    assert np.array_equal(p, original)


@pytest.mark.parametrize("indices,channel,delta", [
    ([0], 3, 4), ([-1], 3, 4), ([100], 3, 6), ([100], 3, -6),
    ([100, 101], 3, 4), ([100, 102], 3, 4), ([100, 101], 3, [4, 3]),
    (slice(100, 600), 0, 3), ([100], 5, 4), ([100], 2, -499),
    (slice(210, 410, 15), 3, 4),
])
def test_unconfirmed_spikes_drift_and_limits(indices, channel, delta):
    p = np.full((600, 6), 500)
    p[indices, channel] += delta
    with pytest.raises(ValueError):
        stationary_report(p)


def test_immediate_start_remains_strict():
    stream = object.__new__(Stream)
    p = np.full((5, 6), 500)
    p[2, 3] += 4
    values = iter(p)
    stream.sample = lambda previous, log: (next(values), previous + 1)
    with pytest.raises(ValueError, match="unstable start"):
        stream.collect(None)


def test_resting_j3_pair_audited():
    p = np.tile([487,786,11,187,498,489], (600,1))
    p[100:103,2] = [16,10,15]
    p[107,2] = 8
    original = p.copy()
    assert stationary_report(p)["recovered_j3_pairs"] == [[100,102]]
    assert np.array_equal(original,p)


@pytest.mark.parametrize("ix,values", [
    ([100,101],[15,15]), ([100,102],[15,7]), ([100,102],[16,17]),
    ([100,102,104],[15,15,15]), ([100,101,102],[15,14,15]),
    ([2,4],[15,15]), ([595,597],[15,15]),
    ([100,102,105,106],[15,15,8,8]),
])
def test_uncertain_pair_rejected(ix,values):
    p = np.tile([487,786,11,187,498,489], (600,1))
    p[ix,2]=values
    with pytest.raises(ValueError):
        stationary_report(p)


def test_mixed_joint_cluster_still_rejected():
    p = np.full((600,6),500)
    p[100,2]=504
    p[102,0]=504
    with pytest.raises(ValueError):
        stationary_report(p)


def test_j4_requires_independent_optical_evidence():
    p = np.full((600,6),500)
    p[100,3] = 506
    ts = np.arange(600)*100_000_000
    key = str(ts[100])
    good = [[int(ts[100]+i*50_000_000),264.,125.,-43.,-39.,260.] for i in range(-8,9)]
    with pytest.raises(ValueError):
        stationary_report(p,ts,{})
    with pytest.raises(ValueError):
        stationary_report(p,ts,{key:good[:7]+good[10:]})
    shifted = [r.copy() for r in good]
    shifted[8][1] += .5
    with pytest.raises(ValueError):
        stationary_report(p,ts,{key:shifted})
    assert stationary_report(p,ts,{key:good})["optical_j4_indices"]==[100]
    p[100,3] = 507
    with pytest.raises(ValueError):
        stationary_report(p,ts,{key:good})
    p[100,3] = p[101,3] = 506
    with pytest.raises(ValueError):
        stationary_report(p,ts,{key:good})


def test_boundary_density_and_neighbor_checks_survive_optical_mode():
    p = np.full((1200,6),500)
    p[420:780:24,0] = 504
    for half in np.split(p,2):
        stationary_report(half)
    with pytest.raises(ValueError,match="excess spike density"):
        stationary_report(p,np.arange(1200),{})
    p[:] = 500
    p[610:613,2]=[497,504,499]
    with pytest.raises(ValueError,match="unconfirmed recovery"):
        stationary_report(p,np.arange(1200),{})
