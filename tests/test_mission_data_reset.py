"""Option B: discard pre-mission samples once per new mission-lease session."""

from copy import deepcopy
from pathlib import Path

import numpy as np
import pytest
import yaml

from docker.deployment_readiness import evaluate_readiness
from docker.deployment_runtime import DeploymentRuntime
from docker.mission_lease import mission_session
from src.core.deployment_estimator import DeploymentEstimator
from src.core.multifidelity_estimator import UpdateStatus

SCENARIO = Path("docker/scenarios/sitl_three_drone_two_obstacles.yaml")
IDS = ["uav_1", "uav_2", "uav_3"]


def manifest(reset=True):
    data = yaml.safe_load(SCENARIO.read_text())
    data["estimator"]["reset_on_mission_start"] = reset
    return data


def lease(runtime, now, session="s1", enabled=True, ids=IDS):
    return dict(scenario_hash=runtime.scenario.scenario_hash, session=session,
                vehicle_ids=list(ids), timestamp=now, expires_at=now + 0.5, enabled=enabled)


def request(runtime, vehicle, rid, t, position=(15.0, 15.0)):
    return dict(scenario_hash=runtime.scenario.scenario_hash, vehicle_id=vehicle,
                request_id=rid, timestamp=t, position=list(position), heading=0.0)


def warmed_runtime(reset=True):
    runtime = DeploymentRuntime(manifest(reset), grid_points=9)
    for k, t in enumerate((0.0, 0.5)):
        runtime.sample(request(runtime, "uav_3", f"a{k}", t))
        runtime.sample(request(runtime, "uav_1", f"g{k}", t, (14.0, 15.0)))
    assert runtime.tick(1.0)["version"] == 1
    return runtime


def test_mission_session_requires_valid_enabled_lease_for_whole_team():
    runtime = DeploymentRuntime(manifest(), grid_points=9)
    h = runtime.scenario.scenario_hash
    assert mission_session(lease(runtime, 10.0), h, IDS, 10.1) == "s1"
    assert mission_session(lease(runtime, 10.0, enabled=False), h, IDS, 10.1) is None
    assert mission_session(lease(runtime, 10.0, ids=IDS[:2]), h, IDS, 10.1) is None
    assert mission_session(lease(runtime, 10.0), "other", IDS, 10.1) is None
    assert mission_session(lease(runtime, 10.0), h, IDS, 11.0) is None  # expired
    assert mission_session({"garbage": 1}, h, IDS, 10.1) is None


def test_core_reset_keeps_published_posterior_and_returns_gp_to_prior():
    runtime = warmed_runtime()
    est = runtime.estimator.estimator
    before = est.latest_posterior
    assert est.low_sample_count > 0 and est.high_sample_count > 0
    prior = DeploymentRuntime(manifest(), grid_points=9).estimator.estimator._gp
    est.reset_data()
    assert est.low_sample_count == est.high_sample_count == est.pending_count == 0
    assert est.latest_posterior is before and est.version == 1
    query = est.settings.query_points
    assert np.allclose(est._gp.predict_high(query).variance, prior.predict_high(query).variance)
    diagnostics = est.filter_diagnostics
    assert diagnostics["retained_total"] == diagnostics["received"] == 0
    assert diagnostics["accepted_low"] == diagnostics["accepted_high"] == 0
    assert diagnostics["data_resets"] == 1


def test_runtime_resets_once_per_session_and_fits_only_mission_data():
    runtime = warmed_runtime()
    now = 5.0
    assert runtime.start_mission(lease(runtime, now), now)
    assert not runtime.start_mission(lease(runtime, now + 0.1), now + 0.1)  # same session
    assert runtime.mission_data["session"] == "s1"
    assert runtime.mission_data["started_at"] == now
    est = runtime.estimator.estimator
    # A late pre-mission sample is dropped; a mission sample is kept.
    late = runtime.sample(request(runtime, "uav_3", "late", 4.9))
    assert late["submitted"] == 0 and runtime.mission_data["dropped_before_start"] == late["count"]
    runtime.sample(request(runtime, "uav_1", "m0", 5.2, (14.0, 15.0)))
    packet = runtime.tick(6.0)
    assert packet["version"] == 2 and packet["model_updated"]
    retained = est._low_buffer.retained + est._high_buffer.retained
    assert retained and all(o.timestamp >= now for o in retained)
    # A new mission run (new session) resets again.
    assert runtime.start_mission(lease(runtime, 20.0, session="s2"), 20.0)
    assert est.filter_diagnostics["data_resets"] == 2


def test_target_stays_published_between_reset_and_first_mission_update():
    runtime = warmed_runtime()
    runtime.start_mission(lease(runtime, 5.0), 5.0)
    packet = runtime.tick(5.5)  # no mission data yet
    assert packet is not None and packet["version"] == 1 and not packet["model_updated"]


def test_reset_disabled_by_default_and_flag_validated():
    runtime = warmed_runtime(reset=False)
    assert not runtime.start_mission(lease(runtime, 5.0), 5.0)
    assert runtime.estimator.estimator.low_sample_count > 0
    data = yaml.safe_load(SCENARIO.read_text())
    data["estimator"].pop("reset_on_mission_start", None)
    assert DeploymentEstimator(data, "h").reset_on_mission_start is False
    data["estimator"]["reset_on_mission_start"] = "yes"
    with pytest.raises(ValueError):
        DeploymentEstimator(data, "h")


def status(now, *, low=0, high=0, started_at=None, version=3):
    value = dict(scenario_hash="h", timestamp=now, posterior_version=version,
                 low_sample_count=low, high_sample_count=high,
                 sample_filter=dict(enabled=True, accepted_low=0, accepted_high=0))
    if started_at is not None:
        value["mission_data"] = dict(session="s1", started_at=started_at, dropped_before_start=0)
    return value


def central_reasons(now, value):
    result = evaluate_readiness(manifest(), "h", now, value, {}, {}, {}, {})
    return [r for r in result["reasons"] if "central" in r]


def test_readiness_tolerates_empty_buffers_only_shortly_after_mission_reset():
    period = manifest()["estimator"]["update_period_s"]
    assert central_reasons(10.0, status(10.0)) != []
    assert central_reasons(10.0, status(10.0, started_at=9.0)) == []
    late = 9.0 + 2 * period + 1.5
    assert central_reasons(late, status(late, started_at=9.0)) != []
    assert central_reasons(10.0, status(10.0, started_at=9.0, version=0)) != []
    assert central_reasons(10.0, status(10.0, low=3, high=2, started_at=1.0)) == []


def test_reset_with_information_replacement_refills_from_zero():
    data = manifest()
    data["estimator"]["retention"].update(on_full="information", replacement_min_improvement=1e-8,
                                          max_total_samples=6)
    runtime = DeploymentRuntime(data, grid_points=9)
    for k in range(4):
        runtime.sample(request(runtime, "uav_3", f"a{k}", 0.5 * k, (10.0 + 4 * k, 15.0)))
        runtime.sample(request(runtime, "uav_1", f"g{k}", 0.5 * k, (14.0, 10.0 + 4 * k)))
    runtime.tick(2.0)
    est = runtime.estimator.estimator
    assert est.low_sample_count + est.high_sample_count == 6
    assert runtime.start_mission(lease(runtime, 3.0), 3.0)
    runtime.sample(request(runtime, "uav_3", "m0", 3.1, (30.0, 30.0)))
    runtime.sample(request(runtime, "uav_1", "m1", 3.1, (20.0, 20.0)))
    packet = runtime.tick(4.0)
    assert packet["model_updated"]
    assert 0 < est.low_sample_count + est.high_sample_count <= 6
    assert est.filter_diagnostics["replaced"] == 0
    assert all(o.timestamp >= 3.0 for o in est._low_buffer.retained + est._high_buffer.retained)
