"""Contracts for the illustrative aerial/ground observation figure."""

from __future__ import annotations

from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
import pytest

from examples.plot_observation_resolution import (
    DEFAULT_AERIAL_RESOLUTION,
    DEFAULT_EXTENT,
    DEFAULT_GROUND_RESOLUTION,
    full_domain_maps,
    observation_grid,
    plot_full_domain_maps,
    plot_observation_resolution,
    synthetic_field,
)


def test_observation_grids_share_extent_and_expose_resolution_ratio() -> None:
    aerial = observation_grid(DEFAULT_EXTENT, DEFAULT_AERIAL_RESOLUTION)
    ground = observation_grid(DEFAULT_EXTENT, DEFAULT_GROUND_RESOLUTION)

    assert aerial.values.shape == (10, 10)
    assert ground.values.shape == (100, 100)
    assert ground.values.size == 100 * aerial.values.size
    np.testing.assert_allclose(aerial.edges[[0, -1]], [0.0, DEFAULT_EXTENT])
    np.testing.assert_allclose(ground.edges[[0, -1]], [0.0, DEFAULT_EXTENT])


def test_synthetic_field_has_one_peak_with_monotonic_falloff() -> None:
    coordinates = np.linspace(0.0, DEFAULT_EXTENT, 101)
    x, y = np.meshgrid(coordinates, coordinates)
    values = synthetic_field(x, y)
    maxima = np.argwhere(values == np.max(values))

    assert maxima.shape == (1, 2)
    row, column = maxima[0]
    assert np.all(np.diff(values[row, : column + 1]) > 0.0)
    assert np.all(np.diff(values[row, column:]) < 0.0)
    assert np.all(np.diff(values[: row + 1, column]) > 0.0)
    assert np.all(np.diff(values[row:, column]) < 0.0)


@pytest.mark.parametrize(
    ("extent", "resolution"),
    [(0.0, 1.0), (10.0, 0.0), (10.0, 3.0)],
)
def test_observation_grid_rejects_invalid_discretizations(
    extent: float, resolution: float
) -> None:
    with pytest.raises(ValueError):
        observation_grid(extent, resolution)


def test_plot_is_deterministic_and_contains_only_bare_heatmaps(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    captured: list[plt.Figure] = []
    monkeypatch.setattr(plt, "close", lambda figure: captured.append(figure))
    aerial_output = tmp_path / "aerial_observation.png"
    ground_output = tmp_path / "ground_observation.png"

    result = plot_observation_resolution(aerial_output, ground_output, dpi=100)

    assert result == (aerial_output, ground_output)
    assert aerial_output.is_file()
    assert ground_output.is_file()
    assert aerial_output.stat().st_size > 1_000
    assert ground_output.stat().st_size > 5_000
    assert len(captured) == 2
    for figure in captured:
        assert len(figure.axes) == 1
        assert figure.texts == []
        assert figure.legends == []
        axis = figure.axes[0]
        assert axis.get_title() == ""
        assert axis.get_xlabel() == ""
        assert axis.get_ylabel() == ""
        assert not axis.axison
        assert axis.collections[0].get_cmap().name == "YlOrRd"
    assert captured[0].axes[0].collections[0].get_array().size == 100
    assert captured[1].axes[0].collections[0].get_array().size == 10_000
    assert captured[0].axes[0].collections[0].get_clim() == (0.0, 1.0)
    assert captured[1].axes[0].collections[0].get_clim() == (0.0, 1.0)


def test_full_domain_maps_separate_observed_and_unexplored_regions() -> None:
    maps = full_domain_maps()

    assert maps.estimate.shape == (200, 300)
    assert maps.uncertainty.shape == maps.estimate.shape
    assert maps.observation_weight.shape == maps.estimate.shape
    observed = maps.observation_weight > 0.9
    unexplored = maps.observation_weight < 0.01
    assert np.max(maps.estimate[observed]) > 0.95
    assert np.all(maps.estimate[unexplored] > 0.3)
    assert np.all(maps.estimate[unexplored] < 0.6)
    assert np.mean(maps.uncertainty[observed]) < 0.15
    assert np.mean(maps.uncertainty[unexplored]) > 0.85


def test_observation_support_has_a_circular_footprint() -> None:
    maps = full_domain_maps()
    x = 0.5 * (maps.x_edges[:-1] + maps.x_edges[1:])
    y = 0.5 * (maps.y_edges[:-1] + maps.y_edges[1:])

    def weight_at(x_position: float, y_position: float) -> float:
        column = int(np.argmin(np.abs(x - x_position)))
        row = int(np.argmin(np.abs(y - y_position)))
        return float(maps.observation_weight[row, column])

    assert weight_at(8.05, 10.05) == pytest.approx(1.0)
    assert weight_at(12.85, 10.05) == pytest.approx(1.0)
    assert weight_at(3.05, 5.05) < 0.85
    radial_weights = np.asarray(
        [
            weight_at(1.05, 10.05),
            weight_at(14.95, 10.05),
            weight_at(8.05, 3.05),
            weight_at(8.05, 16.95),
        ]
    )
    np.testing.assert_allclose(radial_weights, radial_weights[0], atol=1.0e-12)


def test_explored_to_unexplored_transition_is_broad_and_smooth() -> None:
    maps = full_domain_maps()
    x = 0.5 * (maps.x_edges[:-1] + maps.x_edges[1:])
    y = 0.5 * (maps.y_edges[:-1] + maps.y_edges[1:])
    center_row = int(np.argmin(np.abs(y - 10.0)))
    left_transition = (x[:-1] > 0.5) & (x[:-1] < 5.5)

    weight_step = np.abs(np.diff(maps.observation_weight[center_row]))
    uncertainty_step = np.abs(np.diff(maps.uncertainty[center_row]))
    estimate_step = np.abs(np.diff(maps.estimate[center_row]))
    assert np.max(weight_step[left_transition]) < 0.025
    assert np.max(uncertainty_step[left_transition]) < 0.02
    assert np.max(estimate_step[left_transition]) < 0.03
    transition_cells = np.count_nonzero(
        (maps.observation_weight > 0.05) & (maps.observation_weight < 0.95)
    )
    assert transition_cells > 25_000


def test_full_domain_plot_writes_separate_bare_estimate_and_uncertainty_files(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    captured: list[plt.Figure] = []
    monkeypatch.setattr(plt, "close", lambda figure: captured.append(figure))
    estimate_output = tmp_path / "density_estimate.png"
    uncertainty_output = tmp_path / "mfgp_uncertainty.png"

    result = plot_full_domain_maps(estimate_output, uncertainty_output, dpi=100)

    assert result == (estimate_output, uncertainty_output)
    assert estimate_output.is_file()
    assert uncertainty_output.is_file()
    assert estimate_output.stat().st_size > 5_000
    assert uncertainty_output.stat().st_size > 5_000
    assert len(captured) == 2
    assert captured[0].axes[0].collections[0].get_cmap().name == "YlOrRd"
    assert captured[1].axes[0].collections[0].get_cmap().name == "Greys"
    for figure in captured:
        assert len(figure.axes) == 1
        assert not figure.axes[0].axison
        assert figure.axes[0].collections[0].get_array().size == 60_000
