"""Deterministic contracts for the standalone Zhang et al. baseline."""

from __future__ import annotations

from pathlib import Path

import numpy as np

from evaluation.multifidelity_ablation_io import load_archive
from evaluation.plot_zhang_baseline import plot_zhang_baseline
from evaluation.run_zhang_baseline import run_zhang_baseline
from evaluation.zhang import (
    ZhangParameters,
    ZhangSimulation,
    cell_adjacency,
    distributed_target_allocation,
    limited_ground_centroids,
    paper_scalar_fields,
    power_diagram_labels,
    uniform_grid,
)
from evaluation.zhang_io import ZHANG_BASELINE_RAW_ARCHIVE_KIND


def test_power_diagram_weights_expand_a_cell_and_find_only_edge_neighbors() -> None:
    points, _, shape = uniform_grid((0.0, 4.0, 0.0, 2.0), (3, 5))
    positions = np.asarray(((0.0, 1.0), (4.0, 1.0)))

    unweighted = power_diagram_labels(points, positions, np.zeros(2))
    expanded = power_diagram_labels(points, positions, np.asarray((0.0, 5.0)))

    assert np.count_nonzero(expanded == 1) > np.count_nonzero(unweighted == 1)
    np.testing.assert_array_equal(
        cell_adjacency(unweighted, shape, 2),
        np.asarray(((False, True), (True, False))),
    )


def test_distributed_target_allocation_conserves_load_and_consenses_ratio() -> None:
    result = distributed_target_allocation(
        initial_loads=np.asarray((4, 0)),
        initial_masses=np.asarray((1.0, 1.0)),
        adjacency=np.asarray(((False, True), (True, False))),
        gain=0.25,
        iterations=40,
        rng=np.random.default_rng(7),
    )

    np.testing.assert_array_equal(result.target_loads, np.asarray((2, 2)))
    assert int(np.sum(result.target_loads)) == 4
    np.testing.assert_allclose(result.ratios, np.asarray((2.0, 2.0)), atol=1e-10)
    np.testing.assert_allclose(result.target_masses, np.asarray((1.0, 1.0)))


def test_limited_ground_centroids_use_parent_cell_and_sensing_disk() -> None:
    points, weights, _ = uniform_grid((0.0, 4.0, 0.0, 2.0), (3, 5))
    high_field = 1.0 + points[:, 0]
    aerial_labels = np.where(points[:, 0] <= 2.0, 0, 1)
    ground_positions = np.asarray(((1.0, 1.0), (3.0, 1.0)))
    ground_parent = np.asarray((0, 1))

    centroids = limited_ground_centroids(
        points,
        weights,
        high_field,
        aerial_labels,
        ground_positions,
        ground_parent,
        sensing_range=1.1,
    )

    assert centroids[0, 0] <= 2.0
    assert centroids[1, 0] > 2.0
    assert np.all(np.linalg.norm(centroids - ground_positions, axis=1) <= 1.1 + 1e-12)


def test_zhang_simulation_is_deterministic_and_reduces_coverage_cost() -> None:
    points, weights, shape = uniform_grid((-1.5, 1.5, -1.5, 1.5), (31, 31))
    low_field, high_field = paper_scalar_fields(points)
    aerial = np.asarray(((-1.0, 0.8), (1.0, -0.8)))
    ground = np.asarray(
        (
            (-1.2, -1.1),
            (-0.8, -1.0),
            (-0.4, -1.2),
            (0.4, -1.0),
            (0.8, -1.2),
            (1.2, -1.0),
        )
    )
    parameters = ZhangParameters(
        dt=0.05,
        deployment_tolerance=2e-2,
        deployment_max_steps=200,
        consensus_iterations=50,
        ground_sensing_range=0.45,
    )

    def execute() -> tuple[np.ndarray, np.ndarray]:
        simulation = ZhangSimulation(
            points=points,
            integration_weights=weights,
            grid_shape=shape,
            low_field=low_field,
            high_field=high_field,
            aerial_positions=aerial,
            ground_positions=ground,
            parameters=parameters,
            rng=np.random.default_rng(11),
        )
        costs = [simulation.locational_cost()]
        for _ in range(100):
            simulation.step()
            costs.append(simulation.locational_cost())
        return np.asarray(costs), simulation.ground_positions.copy()

    first_costs, first_positions = execute()
    second_costs, second_positions = execute()
    np.testing.assert_array_equal(first_costs, second_costs)
    np.testing.assert_array_equal(first_positions, second_positions)
    assert np.all(np.isfinite(first_costs))
    assert first_costs[-1] < first_costs[0]


def test_zhang_lr_restricts_low_field_cells_and_changes_aerial_behavior() -> None:
    points, weights, shape = uniform_grid((-1.5, 1.5, -1.5, 1.5), (41, 41))
    low_field, high_field = paper_scalar_fields(points)
    aerial = np.asarray(((-1.0, -0.8), (1.0, 0.8)))
    ground = np.asarray(
        ((-1.2, -1.0), (-0.6, -1.1), (0.0, -1.0), (0.6, -1.1), (1.2, -1.0))
    )

    def make(aerial_range: float | None) -> ZhangSimulation:
        return ZhangSimulation(
            points=points,
            integration_weights=weights,
            grid_shape=shape,
            low_field=low_field,
            high_field=high_field,
            aerial_positions=aerial,
            ground_positions=ground,
            parameters=ZhangParameters(
                dt=0.1,
                deployment_tolerance=10.0,
                deployment_max_steps=10,
                consensus_gain=0.02,
                consensus_iterations=20,
                ground_sensing_range=0.45,
                aerial_sensing_range=aerial_range,
            ),
            rng=np.random.default_rng(8),
            deployment_within_mission=True,
        )

    full = make(None)
    limited = make(0.45)
    np.testing.assert_allclose(full.aerial_support_fractions, 1.0)
    assert np.all(limited.aerial_support_fractions > 0.0)
    assert np.all(limited.aerial_support_fractions < 1.0)
    assert np.all(limited.cell_masses < full.cell_masses)

    full.step()
    limited.step()
    assert not np.allclose(limited.aerial_positions, full.aerial_positions)


def test_standalone_runner_sweeps_sensing_range_and_composition(tmp_path: Path) -> None:
    output = tmp_path / "zhang.npz"
    returned = run_zhang_baseline(
        "configs/zhang_baseline_smoke.yaml",
        output,
    )

    assert returned == output
    metadata, values = load_archive(
        output,
        expected_kind=ZHANG_BASELINE_RAW_ARCHIVE_KIND,
    )
    assert metadata["method"] == "zhang"
    assert metadata["obstacle_free"] is True
    assert values["condition_names"].tolist() == [
        "A2/G5-R0.35",
        "A2/G5-R0.55",
        "A3/G6-R0.35",
        "A3/G6-R0.55",
    ]
    assert values["ground_positions"].shape[:3] == (4, 1, 9)
    assert values["aerial_positions"].shape[:3] == (4, 1, 9)
    assert values["locational_cost"].shape == (4, 1, 9)
    assert values["target_loads"].shape == (4, 1, 3)
    np.testing.assert_array_equal(values["target_loads"][0], values["target_loads"][1])
    np.testing.assert_array_equal(values["target_loads"][2], values["target_loads"][3])
    assert np.all(np.isfinite(values["locational_cost"]))
    assert not np.any(values["obstacle_mask"])

    plot_path = tmp_path / "zhang.png"
    assert plot_zhang_baseline(output, plot_path, condition="A2/G5-R0.35") == plot_path
    assert plot_path.is_file()
    assert plot_path.stat().st_size > 10_000
