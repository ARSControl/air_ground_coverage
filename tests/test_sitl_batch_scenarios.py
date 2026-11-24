"""Seeded batch scenarios are valid, deterministic and collision-free at start."""

from pathlib import Path

import numpy as np
import pytest
import yaml

from docker.deployment_settings import DeploymentSettings
from docker.sitl_batch_scenarios import generate, mullet_session
from src.core.deployment_scenario import build_scenario


def _base():
    return yaml.safe_load(Path("docker/scenarios/sitl_three_drone.yaml").read_text())


@pytest.mark.parametrize("seed", range(12))
def test_generated_scenario_builds_and_starts_are_clear(seed):
    manifest, starts = generate(seed, _base())
    built = build_scenario(manifest)
    DeploymentSettings.from_manifest(manifest)
    roles = [v["role"] for v in manifest["vehicles"]]
    assert roles == ["ground", "ground", "ground", "aerial"]
    assert starts["uav_1"] == [0.0, 0.0]
    origin = np.asarray(manifest["map"]["origin_m"])
    for point in starts.values():
        p = np.asarray(point)
        assert np.all(p >= origin + 5.0 - 1e-9) and np.all(p <= origin + 55.0 + 1e-9)
        for circle in manifest["map"]["obstacles"]["circles"]:
            gap = np.hypot(*(p - np.asarray(circle["center_m"])))
            assert gap >= circle["radius_m"] + 3.0 - 1e-6
    points = np.asarray(list(starts.values()))
    distances = np.hypot(*(points[:, None, :] - points[None, :, :]).transpose(2, 0, 1))
    assert np.min(distances + np.eye(4) * 1e9) >= 4.0 - 1e-6
    assert 2 <= len(manifest["field"]["components"]) <= 4
    assert built.high_field.shape == (61, 61)


def test_deterministic_and_seed_sensitive():
    assert generate(3, _base()) == generate(3, _base())
    assert generate(3, _base())[0]["field"] != generate(4, _base())[0]["field"]


def test_truth_peak_lands_at_component_center_in_map_frame():
    manifest, _ = generate(5, _base())
    component = manifest["field"]["components"][0]
    manifest["field"]["components"] = [dict(component, amplitude=1.0)]
    built = build_scenario(manifest)
    grid = manifest["map"]
    rows, cols = np.unravel_index(np.argmax(built.high_field), built.high_field.shape)
    north = grid["origin_m"][0] + cols * grid["resolution_m"]
    east = grid["origin_m"][1] + rows * grid["resolution_m"]
    assert abs(north - component["center_m"][0]) <= 0.5 + 1e-9
    assert abs(east - component["center_m"][1]) <= 0.5 + 1e-9


def test_mullet_session_uses_enu_poses_relative_to_reference():
    _, starts = generate(1, _base())
    text = mullet_session(starts)
    session = yaml.safe_load(text)
    assert session["simulation"]["headless"] is True
    fleet = {v["id"]: v for v in session["fleet"]}
    assert [fleet[v]["instance"] for v in ("uav_1", "uav_2", "uav_3", "uav_4")] == [1, 2, 3, 4]
    north, east = starts["uav_3"]
    assert fleet["uav_3"]["pose"][:2] == pytest.approx([east, north], abs=1e-3)
    assert fleet["uav_1"]["pose"][:2] == [0.0, 0.0]
