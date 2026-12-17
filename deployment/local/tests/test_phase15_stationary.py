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
