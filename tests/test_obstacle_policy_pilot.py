"""Deterministic, limited comparison of ground obstacle policies."""

import numpy as np

from evaluation.obstacle_policy_pilot import run_pilot


def test_pilot_is_deterministic_and_preserves_clearance():
    first = run_pilot()
    second = run_pilot()
    for name in ("existing", "cbf"):
        np.testing.assert_array_equal(
            first[name]["trajectory"], second[name]["trajectory"]
        )
        assert first[name]["minimum_clearance"] >= 0
        assert first[name]["stalled_steps"] >= 0


def test_pilot_reports_cbf_filter_and_step_guard_interventions():
    result = run_pilot()
    assert result["cbf"]["cbf_interventions"] > 0
    assert result["cbf"]["infeasible_steps"] == 0
