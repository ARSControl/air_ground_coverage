"""Deterministic contracts for configurable common-corner deployment."""

from __future__ import annotations

from copy import deepcopy

import numpy as np
import pytest
import yaml

from src.core.base import HEDACParams
from src.coupled_config import load_coupled_configuration
from src.coupled_simulation import build_coupled_simulation


def test_composition_protocol_declares_common_lower_left_deployment() -> None:
    for path in (
        "configs/multifidelity_composition.yaml",
        "configs/multifidelity_composition_smoke.yaml",
    ):
        with open(path, encoding="utf-8") as stream:
            document = yaml.safe_load(stream)

        assert document["initialization"] == {
            "position_policy": "corner",
            "corner": "lower_left",
            "corner_fraction": 0.2,
        }


def test_corner_policy_places_both_robot_classes_in_declared_region() -> None:
    aerial, ground = _parameters(aerial_count=2, ground_count=2)

    simulation = build_coupled_simulation(aerial, ground, seed=71)

    for team in (simulation.aerial_team, simulation.ground_team):
        positions = team.get_states()[:, :2]
        assert np.all(positions[:, 0] < 0.2 * simulation.ground_map.shape[1])
        assert np.all(positions[:, 1] < 0.2 * simulation.ground_map.shape[0])
    for state in simulation.ground_team.get_states():
        x_index, y_index = np.rint(state[:2]).astype(int)
        assert simulation.ground_map[y_index, x_index] == 0


def test_corner_candidates_are_nested_across_compositions() -> None:
    mixed_aerial, mixed_ground = _parameters(aerial_count=1, ground_count=1)
    aerial_only_aerial, aerial_only_ground = _parameters(aerial_count=2, ground_count=0)
    ground_only_aerial, ground_only_ground = _parameters(aerial_count=0, ground_count=2)

    mixed = build_coupled_simulation(mixed_aerial, mixed_ground, seed=81)
    aerial_only = build_coupled_simulation(
        aerial_only_aerial, aerial_only_ground, seed=81
    )
    ground_only = build_coupled_simulation(
        ground_only_aerial, ground_only_ground, seed=81
    )

    np.testing.assert_array_equal(
        mixed.aerial_team.get_states()[0], aerial_only.aerial_team.get_states()[0]
    )
    np.testing.assert_array_equal(
        mixed.ground_team.get_states()[0], ground_only.ground_team.get_states()[0]
    )


@pytest.mark.parametrize(
    ("key", "value", "message"),
    (
        ("position_policy", "diagonal", "position_policy"),
        ("corner", "middle", "corner"),
        ("corner_fraction", 0.0, "corner_fraction"),
        ("corner_fraction", 1.1, "corner_fraction"),
    ),
)
def test_invalid_corner_initialization_is_rejected(
    key: str, value: object, message: str
) -> None:
    aerial, ground = _parameters(aerial_count=1, ground_count=1)
    aerial_values = deepcopy(aerial.to_dict())
    ground_values = deepcopy(ground.to_dict())
    aerial_values["initialization"][key] = value
    ground_values["initialization"][key] = value

    with pytest.raises((TypeError, ValueError), match=message):
        build_coupled_simulation(
            HEDACParams.from_dict(aerial_values),
            HEDACParams.from_dict(ground_values),
            seed=91,
        )


def _parameters(
    *, aerial_count: int, ground_count: int
) -> tuple[HEDACParams, HEDACParams]:
    configuration = load_coupled_configuration(
        "configs/multifidelity_composition_smoke.yaml"
    )
    aerial_values = deepcopy(configuration.aerial.to_dict())
    ground_values = deepcopy(configuration.ground.to_dict())
    initialization = {
        "position_policy": "corner",
        "corner": "lower_left",
        "corner_fraction": 0.2,
    }
    aerial_values["initialization"] = deepcopy(initialization)
    ground_values["initialization"] = deepcopy(initialization)
    aerial_values["simulation"]["num_agents"] = aerial_count
    ground_values["simulation"]["num_agents"] = ground_count
    return HEDACParams.from_dict(aerial_values), HEDACParams.from_dict(ground_values)
