"""Constant-memory command statistics match the previous list-based ones."""

import pytest

from docker.deployment_readiness import CommandStats


def _reference(times):
    gaps = [b - a for a, b in zip(times, times[1:])]
    return {
        "received": len(times),
        "last_received_at": times[-1] if times else None,
        "max_gap_s": max(gaps) if gaps else None,
        "mean_rate_hz": (len(times) - 1) / (times[-1] - times[0])
        if len(times) > 1 and times[-1] > times[0] else None,
    }


@pytest.mark.parametrize("times", [[], [1.0], [1.0, 1.05], [1.0, 1.05, 1.4, 1.45, 3.0]])
def test_matches_list_based_statistics(times):
    stats = CommandStats()
    for t in times:
        stats.add(t)
    assert stats.summary() == pytest.approx(_reference(times)) if times else \
        stats.summary() == _reference(times)
