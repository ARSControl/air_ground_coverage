"""Cross-host clock-offset tolerance (``time.max_clock_skew_s``).

A timestamp made on another host may be up to ``max_clock_skew_s`` ahead of the
local clock. The default 0.0 keeps the original single-host rule: a timestamp
from the future is rejected.
"""

from copy import deepcopy

import pytest

from docker.deployment_command_gate import accepted_velocity
from docker.deployment_frame_registry import FrameRegistry, FrameSample
from docker.deployment_ground_runtime import GroundPlannerRuntime
from docker.deployment_planner_runtime import PlannerRuntime
from docker.deployment_readiness import evaluate_readiness
from docker.deployment_settings import (
    DeploymentSettings,
    age_ok,
    clock_skew_from_manifest,
)
from docker.mission_lease import lease_expiry, mission_session
from tests.test_deployment_ground_runtime import data as ground_data
from tests.test_deployment_planner_runtime import pose, target
from tests.test_deployment_sitl_readiness import healthy, manifest
from tests.test_mission_lease import lease

AHEAD = 0.001  # the remote stamp is 1 ms in the local future
SKEW = 0.002


def with_skew(value):
    data = manifest()
    data["time"]["max_clock_skew_s"] = value
    return data


def test_age_ok_boundaries():
    assert age_ok(10.0, 10.0, 1.0)
    assert age_ok(10.0, 9.0, 1.0)
    assert not age_ok(10.0, 8.999, 1.0)
    assert not age_ok(10.0, 10.0 + AHEAD, 1.0)
    assert age_ok(10.0, 10.0 + AHEAD, 1.0, SKEW)
    assert age_ok(10.0, 10.0 + 0.999 * SKEW, 1.0, SKEW)
    assert not age_ok(10.0, 10.0 + 2 * SKEW, 1.0, SKEW)
    assert not age_ok(float("nan"), 10.0, 1.0, SKEW)


def test_settings_default_and_validation():
    assert DeploymentSettings.from_manifest(manifest()).clock_skew == 0.0
    assert clock_skew_from_manifest({"vehicles": []}) == 0.0
    assert DeploymentSettings.from_manifest(with_skew(0.05)).clock_skew == 0.05
    for bad in (-0.01, 0.2, True, "x", float("nan")):
        with pytest.raises(ValueError):
            DeploymentSettings.from_manifest(with_skew(bad))


def test_settings_reject_skew_not_below_every_freshness_limit():
    data = with_skew(0.05)
    data["control"]["plan_expiry_s"] = 0.05
    with pytest.raises(ValueError, match="freshness"):
        DeploymentSettings.from_manifest(data)


def _registered_pair(skew):
    registry = FrameRegistry(["a", "b"], "a", min_pairs=3, max_clock_skew=skew)
    for i in range(3):
        t = 10.0 + i * 0.2
        # Both vehicles stamp on a host whose clock is AHEAD of the registry's.
        registry.observe("a", FrameSample(t + AHEAD, (0, 0), (0, 0), i), t)
        registry.observe("b", FrameSample(t + AHEAD, (0, 0), (0, 0.00001), i), t)
    return registry


def test_frame_registry_rejects_future_samples_by_default():
    registry = FrameRegistry(["a", "b"], "a", min_pairs=3)
    with pytest.raises(ValueError):
        registry.observe("a", FrameSample(10.0 + AHEAD, (0, 0), (0, 0), 0), 10.0)


def test_frame_registry_registers_within_tolerance_and_keeps_generation():
    registry = _registered_pair(SKEW)
    generation = registry.generation
    offsets = registry.offsets(10.4)
    assert set(offsets) == {"a", "b"}
    # Freshness of the published offsets also tolerates the future stamp.
    assert set(registry.offsets(10.4 - AHEAD / 2)) == {"a", "b"}
    assert registry.generation == generation
    with pytest.raises(ValueError):
        registry.observe("b", FrameSample(11.0 + 2 * SKEW, (0, 0), (0, 0.00001), 9), 11.0)


def test_frame_registry_from_manifest_reads_tolerance():
    registry = FrameRegistry.from_manifest(with_skew(0.02))
    assert registry.max_clock_skew == 0.02
    assert FrameRegistry.from_manifest(manifest()).max_clock_skew == 0.0
    with pytest.raises(ValueError):
        FrameRegistry(["a"], "a", max_age=0.01, max_clock_skew=0.02)


def test_aerial_planner_accepts_target_from_slightly_ahead_central():
    future = target()
    future["timestamp"] = 10.0 + AHEAD
    with pytest.raises(ValueError, match="future"):
        PlannerRuntime("hash", "uav_3", max_speed=1, max_age=2).plan(future, pose(), 10.0)
    plan = PlannerRuntime("hash", "uav_3", max_speed=1, max_age=2, clock_skew=SKEW).plan(
        future, pose(), 10.0
    )
    assert plan["vehicle_id"] == "uav_3"


def test_ground_planner_accepts_teammate_pose_from_slightly_ahead_host():
    tgt, poses = ground_data()
    poses["b"]["timestamp"] = 10.5 + AHEAD
    with pytest.raises(ValueError, match="future"):
        GroundPlannerRuntime("hash", ["a", "b"], max_speed=0.5, max_age=2).plan(tgt, poses, 10.5)
    runtime = GroundPlannerRuntime("hash", ["a", "b"], max_speed=0.5, max_age=2, clock_skew=SKEW)
    assert len(runtime.plan(tgt, poses, 10.5)) == 2


def test_lease_from_slightly_ahead_mission_runner():
    early = 10.0 - AHEAD
    assert lease_expiry(lease(), "s", "a", early) == 0
    assert lease_expiry(lease(), "s", "a", early, SKEW) == 10.5
    assert lease_expiry(lease(), "s", "a", 10.0 - 2 * SKEW, SKEW) == 0
    assert lease_expiry(lease(), "s", "a", 10.6, SKEW) == 0  # expiry is never extended
    assert mission_session(lease(), "s", ["a", "b"], early) is None
    assert mission_session(lease(), "s", ["a", "b"], early, SKEW) == "run-a"


def test_readiness_tolerates_slightly_ahead_agents_only_when_configured():
    data, status, frames, agents, poses, plans = healthy()
    now = 10.0 - AHEAD  # every packet is stamped 10.0, so it is 1 ms in the future
    frames = deepcopy(frames)
    assert not evaluate_readiness(data, "s", now, status, frames, agents, poses, plans)["ready"]
    data["time"]["max_clock_skew_s"] = SKEW
    result = evaluate_readiness(data, "s", now, status, frames, agents, poses, plans)
    assert result["ready"], result["reasons"]
    data["time"]["max_clock_skew_s"] = AHEAD / 2
    assert not evaluate_readiness(data, "s", now, status, frames, agents, poses, plans)["ready"]


def test_command_gate_default_is_strict_and_tolerance_is_opt_in():
    plan = dict(scenario_hash="s", vehicle_id="a", timestamp=10.0 + AHEAD,
                expires_at=11.0, velocity=[0.1, 0.0])
    kwargs = dict(registered=True, mission=True, max_speed=0.5)
    assert accepted_velocity(plan, "s", "a", 10.0, **kwargs) is None
    assert accepted_velocity(plan, "s", "a", 10.0, clock_skew=SKEW, **kwargs) is not None
    assert accepted_velocity(plan, "s", "a", 11.0, clock_skew=SKEW, **kwargs) is None
