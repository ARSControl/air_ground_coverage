"""Deterministic circular ground-obstacle generation and integration tests."""

from __future__ import annotations

from copy import deepcopy

import numpy as np
import pytest

from src.core.base import HEDACParams
from src.core.obstacles import generate_circular_obstacle_map, line_of_sight_is_clear
from src.coupled_config import load_coupled_configuration
from src.coupled_simulation import build_coupled_simulation


def test_circular_obstacle_map_is_seeded_separated_and_has_requested_radius() -> None:
    first = generate_circular_obstacle_map(
        (31, 37), count=5, radius=2.0, resolution=1.0, seed=17
    )
    repeated = generate_circular_obstacle_map(
        (31, 37), count=5, radius=2.0, resolution=1.0, seed=17
    )
    different = generate_circular_obstacle_map(
        (31, 37), count=5, radius=2.0, resolution=1.0, seed=18
    )

    np.testing.assert_array_equal(first.occupancy, repeated.occupancy)
    np.testing.assert_array_equal(first.centers, repeated.centers)
    assert not np.array_equal(first.centers, different.centers)
    assert first.centers.shape == (5, 2)
    assert first.radius == 2.0
    assert first.occupancy.dtype == np.int32
    assert set(np.unique(first.occupancy)).issubset({0, 1})
    for center in first.centers:
        x_index = int(round(center[0]))
        y_index = int(round(center[1]))
        assert first.occupancy[y_index, x_index] == 1
    pairwise = np.linalg.norm(
        first.centers[:, None, :] - first.centers[None, :, :], axis=2
    )
    pairwise += np.eye(first.centers.shape[0]) * 1.0e9
    assert np.all(pairwise > 2.0 * first.radius)


def test_zero_obstacles_returns_empty_free_map() -> None:
    generated = generate_circular_obstacle_map(
        (9, 11), count=0, radius=1.0, resolution=1.0, seed=3
    )
    assert generated.centers.shape == (0, 2)
    assert not np.any(generated.occupancy)


def test_line_of_sight_rejects_blocked_segments_and_occupied_endpoints() -> None:
    occupancy = np.zeros((11, 11), dtype=np.int32)
    occupancy[3:8, 5] = 1

    assert line_of_sight_is_clear(occupancy, (2.0, 1.0), (8.0, 1.0))
    assert not line_of_sight_is_clear(occupancy, (2.0, 5.0), (8.0, 5.0))
    assert not line_of_sight_is_clear(occupancy, (2.0, 5.0), (5.0, 5.0))
    assert line_of_sight_is_clear(occupancy, (2.0, 5.0), (2.0, 5.0))


def test_line_of_sight_treats_obstacle_boundary_contact_as_blocked() -> None:
    occupancy = np.zeros((7, 7), dtype=np.int32)
    occupancy[3, 3] = 1

    # The occupied raster cell is the closed square [2.5, 3.5]^2.
    assert not line_of_sight_is_clear(occupancy, (1.0, 2.5), (5.0, 2.5))
    assert line_of_sight_is_clear(occupancy, (1.0, 2.49), (5.0, 2.49))


@pytest.mark.parametrize(
    ("start", "end"),
    (((-0.1, 1.0), (2.0, 2.0)), ((1.0, 1.0), (7.0, 2.0))),
)
def test_line_of_sight_rejects_out_of_bounds_endpoints(start, end) -> None:
    with pytest.raises(ValueError, match="map bounds"):
        line_of_sight_is_clear(np.zeros((7, 7)), start, end)


@pytest.mark.parametrize(
    "kwargs, message",
    (
        ({"count": -1, "radius": 1.0}, "count"),
        ({"count": 1, "radius": 0.0}, "radius"),
        ({"count": 1, "radius": 20.0}, "fit inside"),
    ),
)
def test_invalid_obstacle_protocol_is_rejected(kwargs, message: str) -> None:
    with pytest.raises((TypeError, ValueError), match=message):
        generate_circular_obstacle_map((9, 9), resolution=1.0, seed=3, **kwargs)


def test_coupled_obstacles_affect_ground_but_not_aerial_motion_map() -> None:
    configuration = load_coupled_configuration(
        "configs/multifidelity_composition_smoke.yaml"
    )
    aerial_values = deepcopy(configuration.aerial.to_dict())
    ground_values = deepcopy(configuration.ground.to_dict())
    aerial_values["simulation"]["num_agents"] = 1
    ground_values["simulation"]["num_agents"] = 1
    ground_values["simulation"]["num_obstacles"] = 1
    ground_values["simulation"]["obstacles_radius"] = 1.0
    simulation = build_coupled_simulation(
        HEDACParams.from_dict(aerial_values),
        HEDACParams.from_dict(ground_values),
        seed=22,
    )

    assert not np.any(simulation.hedac.map)
    assert np.any(simulation.ground_map)
    assert simulation.ground_obstacle_centers.shape == (1, 2)
    assert simulation.ground_obstacle_radius == 1.0
    assert simulation.coordinator is not None
    np.testing.assert_array_equal(
        simulation.coordinator.low_sensor.obstacle_map, simulation.ground_map != 0
    )
    np.testing.assert_array_equal(
        simulation.coordinator.high_sensor.obstacle_map, simulation.ground_map != 0
    )
    assert np.all(simulation.coordinator.fields.high[simulation.ground_map == 1] == 0.0)
    assert np.all(simulation.coordinator.fields.low[simulation.ground_map == 1] == 0.0)
    initial_ground = simulation.ground_team.get_states()
    assert all(_is_free(simulation.ground_map, state[:2]) for state in initial_ground)
    assert np.all(simulation.hedac.goal_density[simulation.ground_map == 1] == 0.0)

    simulation.run(30)
    for history in simulation.ground_team.get_histories():
        assert all(_is_free(simulation.ground_map, position) for position in history)
    snapshot = simulation.latest_posterior
    assert snapshot is not None
    obstacle_query = _query_obstacle_mask(simulation.ground_map, snapshot.query_points)
    assert np.any(obstacle_query)
    assert np.all(snapshot.density[obstacle_query] == 0.0)


def test_same_episode_seed_reuses_exact_ground_obstacles() -> None:
    configuration = load_coupled_configuration(
        "configs/multifidelity_composition_smoke.yaml"
    )
    first = build_coupled_simulation(configuration.aerial, configuration.ground, seed=8)
    second = build_coupled_simulation(
        configuration.aerial, configuration.ground, seed=8
    )
    third = build_coupled_simulation(configuration.aerial, configuration.ground, seed=9)
    np.testing.assert_array_equal(first.ground_map, second.ground_map)
    np.testing.assert_array_equal(
        first.ground_obstacle_centers, second.ground_obstacle_centers
    )
    assert not np.array_equal(
        first.ground_obstacle_centers, third.ground_obstacle_centers
    )


def _is_free(occupancy: np.ndarray, position: np.ndarray) -> bool:
    x_index = int(np.clip(np.rint(position[0]), 0, occupancy.shape[1] - 1))
    y_index = int(np.clip(np.rint(position[1]), 0, occupancy.shape[0] - 1))
    return bool(occupancy[y_index, x_index] == 0)


def _query_obstacle_mask(occupancy: np.ndarray, query_points: np.ndarray) -> np.ndarray:
    x_indices = np.clip(
        np.rint(query_points[:, 0]).astype(int), 0, occupancy.shape[1] - 1
    )
    y_indices = np.clip(
        np.rint(query_points[:, 1]).astype(int), 0, occupancy.shape[0] - 1
    )
    return occupancy[y_indices, x_indices] == 1
