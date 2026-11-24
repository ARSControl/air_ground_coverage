"""Deployment-path acceptance tests that need neither ROS nor Docker.

They cover the chain ground observation -> central posterior -> aerial target
-> aerial velocity proposal, and consistency of scenarios and launcher profiles.
"""

import json
from pathlib import Path

import numpy as np
import pytest
import yaml

from docker.deployment_frame_registry import FrameRegistry
from docker.deployment_onboard_planner import OnboardPlanner
from docker.deployment_runtime import DeploymentRuntime
from docker.deployment_settings import DeploymentSettings
from docker.validate_deployment import validate

# example_sitl.yaml is an estimator-only fixture, not a deployable scenario.
SCENARIOS = [p for p in sorted(Path("docker/scenarios").glob("*.yaml")) if p.stem != "example_sitl"]


def load(path):
    return yaml.safe_load(Path(path).read_text())


def request(runtime, vehicle, request_id, timestamp, position):
    return {
        "scenario_hash": runtime.scenario.scenario_hash,
        "vehicle_id": vehicle,
        "request_id": request_id,
        "timestamp": timestamp,
        "position": list(position),
        "heading": 0.0,
    }


@pytest.mark.parametrize("path", SCENARIOS, ids=lambda p: p.stem)
def test_every_shipped_scenario_is_deployable(path):
    manifest = load(path)
    settings = DeploymentSettings.from_manifest(manifest)
    FrameRegistry.from_manifest(manifest)
    assert validate(manifest, "laptop")["scenario_hash"]
    for vehicle in manifest["vehicles"]:
        assert validate(manifest, "drone", vehicle["id"])["vehicle_id"] == vehicle["id"]
    ids = [v["id"] for v in manifest["vehicles"]]
    assert len(set(ids)) == len(ids)
    assert settings.max_speed > 0


def test_hardware_scenario_vehicles_match_namespaces_and_roles():
    manifest = load("docker/scenarios/hardware_three_drone.yaml")
    for vehicle in manifest["vehicles"]:
        assert vehicle["namespace"] == "/" + vehicle["id"]
    roles = [v["role"] for v in manifest["vehicles"]]
    assert roles.count("aerial") == 1
    assert roles.count("ground") >= 1
    heights = {v["role"]: v["altitude_m"] for v in manifest["vehicles"]}
    assert heights["aerial"] > heights["ground"] > 0


def test_sitl_launcher_profile_matches_its_scenario():
    profile = json.loads(Path("docker/field_hosts.sitl.json").read_text())
    manifest = load(profile["scenario"])
    assert [d["vehicle"] for d in profile["drones"]] == [
        v["id"] for v in manifest["vehicles"]
    ]
    assert profile["domain"] != 0, "SITL must not share the hardware domain"


def test_ground_observation_changes_aerial_target_and_command():
    manifest = load("docker/scenarios/sitl_three_drone_two_obstacles.yaml")
    runtime = DeploymentRuntime(manifest, grid_points=21)
    hash_ = runtime.scenario.scenario_hash
    settings = DeploymentSettings.from_manifest(manifest)
    ground, aerial = "uav_1", "uav_3"
    assert runtime.sample(request(runtime, aerial, "a0", 0.0, (15.0, 15.0)))["count"]
    first = runtime.tick(0.0)
    assert first is not None

    # A high-fidelity observation away from the aerial robot must move the posterior.
    sample = runtime.sample(request(runtime, ground, "g0", 1.0, (37.0, 35.0)))
    assert sample["count"] and all(o["fidelity"] == "high" for o in sample["observations"])
    second = runtime.tick(1.0)
    assert second is not None and second["version"] == first["version"] + 1
    assert not np.allclose(first["high_mean"], second["high_mean"])
    assert not np.allclose(first["high_variance"], second["high_variance"])
    assert not np.allclose(first["density"], second["density"])

    pose = dict(scenario_hash=hash_, vehicle_id=aerial, position=[20.0, 20.0],
                heading=0.0, frame_session="s")

    def command(target, now):
        planner = OnboardPlanner(
            manifest, hash_, aerial, max_speed=settings.max_speed, max_age=2.0
        )
        planner.receive_pose({**pose, "timestamp": now})
        return planner.plan({**target, "timestamp": now}, now)

    before = command(first, 2.0)
    after = command(second, 2.0)
    assert after["posterior_version"] == second["version"]
    assert not np.allclose(before["velocity"], after["velocity"])
    assert np.linalg.norm(after["velocity"]) <= settings.max_speed + 1e-9


def test_target_is_republished_only_after_scheduled_update():
    manifest = load("docker/scenarios/sitl_three_drone_two_obstacles.yaml")
    runtime = DeploymentRuntime(manifest, grid_points=9)
    runtime.sample(request(runtime, "uav_3", "a0", 0.0, (15.0, 15.0)))
    first = runtime.tick(0.0)
    runtime.sample(request(runtime, "uav_1", "g0", 0.2, (15.0, 15.0)))
    # Before the next scheduled update the target must not change.
    assert runtime.tick(0.2) is None
    assert runtime.tick(0.9) is None
    assert runtime.tick(1.0)["version"] == first["version"] + 1


def test_stale_target_is_rejected_by_aerial_planner():
    manifest = load("docker/scenarios/sitl_three_drone_two_obstacles.yaml")
    runtime = DeploymentRuntime(manifest, grid_points=9)
    runtime.sample(request(runtime, "uav_3", "a0", 0.0, (15.0, 15.0)))
    target = runtime.tick(0.0)
    planner = OnboardPlanner(
        manifest, runtime.scenario.scenario_hash, "uav_3", max_speed=1.0, max_age=2.0
    )
    planner.receive_pose(dict(scenario_hash=runtime.scenario.scenario_hash,
                              vehicle_id="uav_3", timestamp=10.0,
                              position=[15.0, 15.0], heading=0.0, frame_session="s"))
    with pytest.raises(ValueError):
        planner.plan(target, 10.0)
