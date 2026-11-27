"""Mission-health limit on the age of observed vehicle commands
(``time.observed_command_max_age_s``)."""

import pytest
import yaml
from pathlib import Path

from docker.deployment_readiness import CommandStats, stale_command_reasons
from docker.deployment_settings import (
    DEFAULT_OBSERVED_COMMAND_MAX_AGE_S,
    DeploymentSettings,
    observed_command_max_age_from_manifest,
)

BASE = yaml.safe_load(Path("docker/scenarios/my_scenario2.yaml").read_text())


def _with(value):
    manifest = yaml.safe_load(yaml.safe_dump(BASE))
    manifest["time"]["observed_command_max_age_s"] = value
    return manifest


def test_default_keeps_single_host_limit():
    assert "observed_command_max_age_s" not in BASE["time"]
    assert observed_command_max_age_from_manifest(BASE) == 0.25 == DEFAULT_OBSERVED_COMMAND_MAX_AGE_S
    assert observed_command_max_age_from_manifest({}) == 0.25


@pytest.mark.parametrize("value", [1.0, "0.5", 5.0])
def test_valid_values(value):
    assert observed_command_max_age_from_manifest(_with(value)) == float(value)
    DeploymentSettings.from_manifest(_with(value))  # the key does not break settings


@pytest.mark.parametrize("value", [0.0, -1.0, 5.01, float("nan"), float("inf"), True, "x", None])
def test_invalid_values_rejected(value):
    with pytest.raises(ValueError):
        observed_command_max_age_from_manifest(_with(value))


def _stats(*times):
    stats = CommandStats()
    for t in times:
        stats.add(t)
    return stats


def test_stale_reasons_respect_limit():
    # Last commands 0.27 s and 0.10 s old: the seed-1 abort under 0.25 s, healthy under 1.0 s.
    commands = {"uav_1": _stats(99.6, 99.73), "uav_2": _stats(99.9), "uav_3": CommandStats()}
    assert stale_command_reasons(commands, 100.0, 0.25) == [
        "uav_1: no observed fresh ROS command",
        "uav_3: no observed fresh ROS command",
    ]
    assert stale_command_reasons(commands, 100.0, 1.0) == ["uav_3: no observed fresh ROS command"]
    assert stale_command_reasons(commands, 100.8, 1.0) == [
        "uav_1: no observed fresh ROS command",
        "uav_3: no observed fresh ROS command",
    ]
    # Boundary: exactly max_age old is still fresh.
    assert stale_command_reasons({"a": _stats(99.0)}, 100.0, 1.0) == []
