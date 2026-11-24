"""Tests for exact ablation controls and the raw/evaluate/plot pipeline."""

from __future__ import annotations

from copy import deepcopy
from io import StringIO
import os
from pathlib import Path
import subprocess
import sys

import matplotlib.pyplot as plt
import numpy as np
import pytest
import yaml

from evaluation.evaluate_multifidelity_ablation import (
    _time_average,
    evaluate_ablation_archive,
    parse_args as parse_evaluation_args,
)
from evaluation.multifidelity_ablation_io import (
    EVALUATED_ARCHIVE_KIND,
    RAW_ARCHIVE_KIND,
    load_archive,
)
from evaluation.multifidelity_metrics import (
    calibration_95,
    clipped_reconstruction,
    covered_probability_mass,
    footprint_normalized_coverage,
    kl_divergence,
    maximum_density_mass_for_area,
    nrmse,
)
from evaluation.plot_multifidelity_ablation import (
    parse_args as parse_plot_args,
    plot_ablation_evaluation,
)
from evaluation.progress import TerminalProgress
from evaluation.run_multifidelity_ablation import (
    parse_args as parse_run_args,
    run_ablation_simulations,
)
from src.core.multifidelity_gp import MultiFidelityGaussianProcess, RBFKernel
from src.core.multifidelity_gp import KernelHyperparameterBounds
from src.core.observations import Fidelity, Observation
from src.coupled_config import load_coupled_configuration
from src.coupled_simulation import build_coupled_simulation
from src.simulation import build_multifidelity_coordinator


def _gp(*, discrepancy_enabled: bool) -> MultiFidelityGaussianProcess:
    return MultiFidelityGaussianProcess(
        rho=0.8,
        low_kernel=RBFKernel(length_scale=1.5, variance=1.2),
        discrepancy_kernel=RBFKernel(length_scale=0.4, variance=0.35),
        discrepancy_enabled=discrepancy_enabled,
        jitter=1.0e-9,
    )


def test_publication_ablation_config_matches_canonical_protocol() -> None:
    with Path("configs/multifidelity.yaml").open(encoding="utf-8") as stream:
        canonical = yaml.safe_load(stream)
    expected = deepcopy(canonical)
    expected["simulation"]["num_episodes"] = 20
    expected["multifidelity"]["retention"]["take_threshold"] = None
    expected["multifidelity"]["hyperparameter_optimization"]["enabled"] = False
    with Path("configs/multifidelity_ablation.yaml").open(
        encoding="utf-8"
    ) as stream:
        ablation = yaml.safe_load(stream)
    assert ablation == expected


def test_cli_defaults_form_one_direct_three_stage_pipeline(monkeypatch) -> None:
    monkeypatch.setattr(sys, "argv", ["run_multifidelity_ablation.py"])
    run = parse_run_args()
    assert run.config == "configs/multifidelity_ablation.yaml"
    assert run.output == Path("output/multifidelity_ablation_raw.npz")

    monkeypatch.setattr(sys, "argv", ["evaluate_multifidelity_ablation.py"])
    evaluation = parse_evaluation_args()
    assert evaluation.input == run.output
    assert evaluation.output == Path(
        "output/multifidelity_ablation_evaluated.npz"
    )

    monkeypatch.setattr(sys, "argv", ["plot_multifidelity_ablation.py"])
    plot = parse_plot_args()
    assert plot.input == evaluation.output
    assert plot.output == Path("output/multifidelity_ablation_metrics.png")


def test_terminal_progress_reports_start_completion_and_context() -> None:
    stream = StringIO()
    progress = TerminalProgress(
        "Simulation", width=10, target_updates=4, stream=stream
    )
    for completed in range(11):
        progress.update(completed, 10, f"step={completed}/10")
    output = stream.getvalue()
    assert "  0.00%" in output
    assert "100.00%" in output
    assert "step=10/10" in output
    assert "elapsed=" in output
    assert "eta=" in output


@pytest.mark.parametrize(
    "script",
    (
        "evaluation/run_multifidelity_ablation.py",
        "evaluation/evaluate_multifidelity_ablation.py",
        "evaluation/plot_multifidelity_ablation.py",
    ),
)
def test_cli_scripts_support_direct_execution(
    script: str, tmp_path: Path
) -> None:
    environment = os.environ.copy()
    environment["MPLCONFIGDIR"] = str(tmp_path / "mplconfig")
    completed = subprocess.run(
        [sys.executable, script, "--help"],
        cwd=Path.cwd(),
        env=environment,
        capture_output=True,
        text=True,
        check=False,
    )
    assert completed.returncode == 0, completed.stderr
    assert "usage:" in completed.stdout


def test_disabled_discrepancy_is_exact_zero_process() -> None:
    query = np.array([[0.0, 0.0], [1.0, 0.0]])
    enabled_gp = _gp(discrepancy_enabled=True)
    disabled_gp = _gp(discrepancy_enabled=False)
    enabled = enabled_gp.predict_high(query)
    disabled = disabled_gp.predict_high(query)

    np.testing.assert_allclose(
        enabled.variance - disabled.variance,
        np.full(query.shape[0], 0.35),
    )
    np.testing.assert_allclose(
        disabled.variance,
        np.full(query.shape[0], 0.8**2 * 1.2),
    )
    with pytest.raises(ValueError, match="discrepancy is disabled"):
        disabled_gp.fit_hyperparameters(
            query[:1],
            np.array([0.2]),
            0.01,
            query[1:],
            np.array([0.4]),
            0.01,
            bounds=KernelHyperparameterBounds(),
        )


def test_metric_definitions_have_expected_simple_values() -> None:
    weights = np.ones(2)
    truth = np.array([0.25, 0.75])
    assert kl_divergence(truth, truth, weights) == pytest.approx(0.0, abs=1e-12)
    assert nrmse(np.array([0.0, 2.0]), np.array([0.0, 1.0])) == pytest.approx(
        np.sqrt(0.5) / 2.0
    )
    np.testing.assert_array_equal(
        clipped_reconstruction(np.array([-3.0, 0.0, 1.5])),
        np.array([0.0, 0.0, 1.5]),
    )
    assert nrmse(np.array([0.0, 2.0]), np.array([-3.0, 1.0])) == pytest.approx(
        np.sqrt(0.5) / 2.0
    )
    assert calibration_95(
        np.array([0.0, 2.0]),
        np.array([0.0, 0.0]),
        np.array([0.01, 0.01]),
    ) == pytest.approx(0.5)
    mass = covered_probability_mass(
        np.array([[1.0, 0.0], [-1.0, 0.0]]),
        np.array([0.6, 0.4]),
        weights,
        np.array([[0.0, 0.0, 0.0]]),
        fov_degrees=90.0,
        sensing_range=2.0,
    )
    assert mass == pytest.approx(0.6)
    oracle_mass = maximum_density_mass_for_area(
        np.array([0.1, 0.2, 0.3, 0.4]),
        np.ones(4),
        area_budget=2.5,
    )
    assert oracle_mass == pytest.approx(0.4 + 0.3 + 0.5 * 0.2)
    assert footprint_normalized_coverage(0.4, oracle_mass) == pytest.approx(0.5)
    assert _time_average(
        np.array([0.0, 1.0]), np.array([0.0, 1.0]), end_time=2.0
    ) == pytest.approx(0.75)


def test_density_area_oracle_uses_free_space_and_fractional_final_cell() -> None:
    density = np.array([0.4, 0.25, 0.15, 0.1])
    weights = np.array([1.0, 2.0, 1.0, 1.0])
    free = np.array([True, True, False, True])

    # The first free cell contributes 0.4 mass and half of the second (one of
    # its two area units) contributes another 0.25 mass.
    maximum = maximum_density_mass_for_area(
        density,
        weights,
        area_budget=2.0,
        free_mask=free,
    )
    assert maximum == pytest.approx(0.65)
    assert footprint_normalized_coverage(0.325, maximum) == pytest.approx(0.5)


def test_footprint_normalized_coverage_rejects_impossible_mass() -> None:
    with pytest.raises(ValueError, match="must not exceed"):
        footprint_normalized_coverage(0.81, 0.8, tolerance=1.0e-12)


def test_low_only_aerial_target_is_invariant_to_new_high_observation() -> None:
    axis = np.linspace(0.0, 2.0, 3)
    grid_x, grid_y = np.meshgrid(axis, axis)
    query = np.column_stack((grid_x.ravel(), grid_y.ravel()))
    aerial = {
        "simulation": {"random_seed": 3},
        "sensor": {"fov_depth": 1.0, "fov_degrees": 360.0},
        "gpr": {"obs_per_step": 1},
        "multifidelity": {
            "rho": 0.8,
            "low_kernel": {"length_scale": 1.0, "variance": 1.0},
            "discrepancy_kernel": {"length_scale": 0.5, "variance": 0.2},
            "low_noise_variance": 0.01,
            "high_noise_variance": 0.001,
            "aerial_target": {
                "source": "low_only_projection",
                "lambda_interest": 1.0,
                "lambda_uncertainty": 0.25,
            },
            "retention": {
                "max_low_samples": 10,
                "max_high_samples": 10,
                "min_low_separation": 0.0,
                "min_high_separation": 0.0,
                "take_threshold": None,
            },
            "hyperparameter_optimization": {"enabled": False},
        },
    }
    ground = {
        "sensor": {"fov_depth": 1.0, "fov_degrees": 90.0},
        "gpr": {"obs_per_step": 1},
    }
    coordinator = build_multifidelity_coordinator(
        aerial,
        ground,
        np.add.outer(axis, axis),
        query,
        grid_x.shape,
        np.ones(query.shape[0]),
        seed=3,
    )
    coordinator.estimator.submit(
        Observation(0.0, "a", (0.5, 0.5), 0.4, Fidelity.LOW, 0.01)
    )
    assert coordinator.estimator.update(0.0).status.value == "updated"
    first_snapshot = coordinator.latest_posterior
    first_target = coordinator.aerial_target(
        axis, axis, np.ones(grid_x.shape), np.ones(grid_x.shape, dtype=bool)
    )
    first_ground = coordinator.ground_density(query, np.ones(query.shape[0]))

    coordinator.estimator.submit(
        Observation(0.1, "g", (1.0, 1.0), 2.0, Fidelity.HIGH, 0.001)
    )
    assert coordinator.estimator.update(0.1).status.value == "updated"
    second_snapshot = coordinator.latest_posterior
    second_target = coordinator.aerial_target(
        axis, axis, np.ones(grid_x.shape), np.ones(grid_x.shape, dtype=bool)
    )
    second_ground = coordinator.ground_density(query, np.ones(query.shape[0]))

    assert first_snapshot is not None and second_snapshot is not None
    np.testing.assert_array_equal(
        first_snapshot.low_only_high_mean, second_snapshot.low_only_high_mean
    )
    np.testing.assert_array_equal(
        first_snapshot.low_only_high_variance,
        second_snapshot.low_only_high_variance,
    )
    np.testing.assert_allclose(first_target, second_target, rtol=0.0, atol=1e-14)
    assert not np.allclose(first_ground, second_ground)


def test_coupled_step_publishes_nonnegative_phase_timings() -> None:
    config = load_coupled_configuration("configs/multifidelity_ablation_smoke.yaml")
    simulation = build_coupled_simulation(config.aerial, config.ground, seed=91)
    result = simulation.step(0)
    durations = np.asarray(
        [
            result.timing.low_collection,
            result.timing.aerial_control,
            result.timing.high_collection,
            result.timing.estimator_update,
            result.timing.ground_control,
            result.timing.total,
        ]
    )
    assert np.all(np.isfinite(durations))
    assert np.all(durations >= 0.0)
    assert result.timing.total >= max(durations[:-1])


def test_raw_evaluation_and_plotting_are_separate_stages(tmp_path: Path) -> None:
    raw_path = tmp_path / "raw.npz"
    evaluated_path = tmp_path / "evaluated.npz"
    plot_path = tmp_path / "ablation.png"

    simulation_progress: list[tuple[int, int, str]] = []
    run_ablation_simulations(
        "configs/multifidelity_ablation_smoke.yaml",
        raw_path,
        episodes=1,
        num_steps=4,
        variants=("full", "no_uncertainty"),
        progress_callback=lambda completed, total, label: simulation_progress.append(
            (completed, total, label)
        ),
    )
    assert simulation_progress[0][0] == 0
    assert simulation_progress[-1][:2] == (8, 8)
    assert "variant=no_uncertainty" in simulation_progress[-1][2]
    raw_metadata, raw = load_archive(raw_path, expected_kind=RAW_ARCHIVE_KIND)
    assert raw_metadata["variants"] == ["full", "no_uncertainty"]
    assert "ground_states" in raw
    assert "posterior_mean" in raw
    assert "kl" not in raw

    evaluation_progress: list[tuple[int, int, str]] = []
    evaluate_ablation_archive(
        raw_path,
        evaluated_path,
        progress_callback=lambda completed, total, label: evaluation_progress.append(
            (completed, total, label)
        ),
    )
    assert evaluation_progress[0][0] == 0
    assert evaluation_progress[-1][0] == evaluation_progress[-1][1]
    assert "coverage" in evaluation_progress[-1][2]
    evaluated_metadata, evaluated = load_archive(
        evaluated_path, expected_kind=EVALUATED_ARCHIVE_KIND
    )
    assert evaluated_metadata["raw_source"] == str(raw_path)
    assert "kl" in evaluated
    assert "coverage" in evaluated
    assert "covered_probability_mass" in evaluated
    assert "coverage_oracle_mass" in evaluated
    assert "coverage_area_fraction" in evaluated
    assert "ground_states" not in evaluated
    assert np.all(np.isfinite(evaluated["final_kl"]))
    np.testing.assert_allclose(
        evaluated["coverage"],
        evaluated["covered_probability_mass"]
        / evaluated["coverage_oracle_mass"][:, :, None],
    )
    assert np.all((evaluated["coverage"] >= 0.0) & (evaluated["coverage"] <= 1.0))
    np.testing.assert_allclose(
        evaluated["coverage_area_fraction"],
        evaluated["coverage_area_budget"] / evaluated["coverage_free_area"],
    )

    returned = plot_ablation_evaluation(evaluated_path, plot_path, bootstrap_samples=20)
    assert returned == plot_path
    assert plot_path.read_bytes().startswith(b"\x89PNG\r\n\x1a\n")
    image = plt.imread(plot_path)
    assert image.shape[0] > 500
    assert image.shape[1] > 500
