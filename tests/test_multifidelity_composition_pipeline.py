"""Tests for the closed-loop team-composition reconstruction pipeline."""

from __future__ import annotations

import os
from pathlib import Path
import subprocess
import sys

import matplotlib.pyplot as plt
import numpy as np
import pytest
import yaml

import evaluation.plot_multifidelity_scenario_comparison as scenario_plot
from evaluation.evaluate_multifidelity_composition import (
    evaluate_composition_archive,
    parse_args as parse_evaluation_args,
)
from evaluation.multifidelity_composition_io import (
    EVALUATED_ARCHIVE_KIND,
    RAW_ARCHIVE_KIND,
    load_archive,
)
from evaluation.plot_multifidelity_composition import (
    parse_args as parse_plot_args,
    plot_composition_evaluation,
)
from evaluation.run_multifidelity_composition import (
    DEFAULT_AERIAL_COUNTS,
    allocate_retention_caps,
    parse_args as parse_run_args,
    run_composition_sweep,
)


def test_publication_protocol_fixes_ten_robot_composition_sweep() -> None:
    with Path("configs/multifidelity_composition.yaml").open(
        encoding="utf-8"
    ) as stream:
        document = yaml.safe_load(stream)

    protocol = document["composition_sweep"]
    assert document["simulation"]["num_steps"] == 300
    assert protocol["total_robots"] == 10
    assert tuple(protocol["aerial_counts"]) == DEFAULT_AERIAL_COUNTS
    assert protocol["default_scenario"] == "easy_long"
    assert protocol["scenarios"] == {
        "easy_long": {
            "num_steps": 300,
            "num_obstacles": 5,
            "obstacles_radius": 1.0,
        }
    }
    assert protocol["total_retained_samples"] > 0
    assert document["estimator_mode"] == "multifidelity"
    assert (
        document["multifidelity"]["aerial_sensor_period"]
        == document["multifidelity"]["ground_sensor_period"]
    )
    assert (
        document["aerial"]["gpr"]["obs_per_step"]
        == document["ground"]["gpr"]["obs_per_step"]
    )
    assert document["multifidelity"]["retention"]["take_threshold"] is None
    assert document["multifidelity"]["hyperparameter_optimization"]["enabled"]
    assert document["ground"]["simulation"]["num_obstacles"] == 5
    assert document["ground"]["simulation"]["obstacles_radius"] == 1.0


@pytest.mark.parametrize(
    ("aerial_count", "ground_count", "expected"),
    (
        (10, 0, (400, 1)),
        (8, 2, (320, 80)),
        (6, 4, (240, 160)),
        (4, 6, (160, 240)),
        (2, 8, (80, 320)),
        (0, 10, (1, 400)),
    ),
)
def test_retention_budget_is_fixed_and_proportional(
    aerial_count: int,
    ground_count: int,
    expected: tuple[int, int],
) -> None:
    caps = allocate_retention_caps(400, aerial_count, ground_count)
    assert caps == expected
    active_total = (caps[0] if aerial_count else 0) + (caps[1] if ground_count else 0)
    assert active_total == 400


def test_cli_defaults_form_one_direct_three_stage_pipeline(monkeypatch) -> None:
    monkeypatch.setattr(sys, "argv", ["run_multifidelity_composition.py"])
    run = parse_run_args()
    assert run.config == "configs/multifidelity_composition.yaml"
    assert run.output == Path("output/multifidelity_composition_raw.npz")
    assert run.scenario is None

    monkeypatch.setattr(sys, "argv", ["evaluate_multifidelity_composition.py"])
    evaluation = parse_evaluation_args()
    assert evaluation.input == run.output
    assert evaluation.output == Path("output/multifidelity_composition_evaluated.npz")

    monkeypatch.setattr(sys, "argv", ["plot_multifidelity_composition.py"])
    plot = parse_plot_args()
    assert plot.input == evaluation.output
    assert plot.output == Path("output/multifidelity_composition_metrics.png")


@pytest.mark.parametrize(
    "script",
    (
        "evaluation/run_multifidelity_composition.py",
        "evaluation/evaluate_multifidelity_composition.py",
        "evaluation/plot_multifidelity_composition.py",
        "evaluation/plot_multifidelity_scenario_comparison.py",
    ),
)
def test_cli_scripts_support_direct_execution(script: str, tmp_path: Path) -> None:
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


def test_run_cli_defaults_to_all_named_scenarios_without_overwrite(
    tmp_path: Path,
) -> None:
    requested = tmp_path / "composition_raw.npz"
    completed = subprocess.run(
        [
            sys.executable,
            "evaluation/run_multifidelity_composition.py",
            "--config",
            "configs/multifidelity_composition_smoke.yaml",
            "--output",
            str(requested),
            "--episodes",
            "1",
            "--num-steps",
            "4",
            "--no-progress",
        ],
        cwd=Path.cwd(),
        capture_output=True,
        text=True,
        check=False,
    )

    assert completed.returncode == 0, completed.stderr
    easy = tmp_path / "composition_easy_long_raw.npz"
    hard = tmp_path / "composition_hard_short_raw.npz"
    assert easy.is_file()
    assert hard.is_file()
    assert not requested.exists()
    easy_metadata, _ = load_archive(easy, expected_kind=RAW_ARCHIVE_KIND)
    hard_metadata, _ = load_archive(hard, expected_kind=RAW_ARCHIVE_KIND)
    assert easy_metadata["scenario"] == "easy_long"
    assert hard_metadata["scenario"] == "hard_short"


def test_raw_evaluation_and_plotting_support_both_zero_team_endpoints(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    raw_path = tmp_path / "raw.npz"
    evaluated_path = tmp_path / "evaluated.npz"
    plot_path = tmp_path / "composition.png"
    progress: list[tuple[int, int, str]] = []

    run_composition_sweep(
        "configs/multifidelity_composition_smoke.yaml",
        raw_path,
        episodes=1,
        num_steps=4,
        progress_callback=lambda completed, total, label: progress.append(
            (completed, total, label)
        ),
    )

    assert progress[0][0] == 0
    assert progress[-1][0] == progress[-1][1]
    raw_metadata, raw = load_archive(raw_path, expected_kind=RAW_ARCHIVE_KIND)
    assert raw_metadata["scenario"] == "easy_long"
    assert raw_metadata["scenario_parameters"] == {
        "num_steps": 4,
        "num_obstacles": 1,
        "obstacles_radius": 1.0,
    }
    assert raw_metadata["compositions"] == ["A2/G0", "A1/G1", "A0/G2"]
    assert raw_metadata["initialization"] == {
        "position_policy": "corner",
        "corner": "lower_left",
        "corner_fraction": 0.2,
    }
    np.testing.assert_array_equal(raw["aerial_counts"], np.array([2, 1, 0]))
    np.testing.assert_array_equal(raw["ground_counts"], np.array([0, 1, 2]))
    assert raw["aerial_states"].shape[:4] == (3, 1, 5, 2)
    assert raw["ground_states"].shape[:4] == (3, 1, 5, 2)
    assert np.all(np.isnan(raw["ground_states"][0]))
    assert np.all(np.isnan(raw["aerial_states"][2]))
    np.testing.assert_array_equal(raw["high_truth"][0], raw["high_truth"][1])
    np.testing.assert_array_equal(raw["high_truth"][1], raw["high_truth"][2])
    assert np.all(raw["low_submitted"][2] == 0)
    assert np.all(raw["high_submitted"][0] == 0)
    assert np.all(raw["posterior_low_samples"] <= 8)
    assert np.all(raw["posterior_high_samples"] <= 8)

    record_count = raw["posterior_version"].size
    for name in (
        "posterior_hyperparameter_fit_performed",
        "posterior_hyperparameter_fit_duration",
        "posterior_low_kernel_length_scale",
        "posterior_low_kernel_variance",
        "posterior_discrepancy_kernel_length_scale",
        "posterior_discrepancy_kernel_variance",
    ):
        assert raw[name].shape == (record_count,)
    assert raw_metadata["hyperparameter_optimization"]["enabled"] is True
    assert np.all(raw["posterior_hyperparameter_fit_duration"] >= 0.0)
    assert np.all(raw["posterior_low_kernel_length_scale"] > 0.0)
    assert np.all(raw["posterior_discrepancy_kernel_length_scale"] > 0.0)

    evaluate_composition_archive(raw_path, evaluated_path)
    evaluated_metadata, evaluated = load_archive(
        evaluated_path, expected_kind=EVALUATED_ARCHIVE_KIND
    )
    assert evaluated_metadata["compositions"] == raw_metadata["compositions"]
    assert evaluated_metadata["scenario"] == "easy_long"
    assert (
        evaluated_metadata["scenario_parameters"] == raw_metadata["scenario_parameters"]
    )
    assert "max(high_mean, 0)" in evaluated_metadata["metric_definitions"]["nrmse"]
    assert "marginal Gaussian" in evaluated_metadata["metric_definitions"]["nlpd"]
    assert "aerial_states" not in evaluated
    assert evaluated_metadata["hyperparameter_optimization"]["enabled"] is True
    np.testing.assert_array_equal(
        evaluated["posterior_hyperparameter_fit_performed"],
        raw["posterior_hyperparameter_fit_performed"],
    )
    np.testing.assert_array_equal(
        evaluated["posterior_discrepancy_kernel_length_scale"],
        raw["posterior_discrepancy_kernel_length_scale"],
    )
    assert np.all(np.isfinite(evaluated["final_nrmse"]))
    assert np.all(np.isfinite(evaluated["time_average_nrmse"]))
    assert np.all(np.isfinite(evaluated["final_kl"]))
    assert np.all(np.isfinite(evaluated["time_average_kl"]))
    assert np.all(np.isfinite(evaluated["final_nlpd"]))
    assert np.all(np.isfinite(evaluated["time_average_nlpd"]))
    assert np.all(
        (evaluated["final_calibration_95"] >= 0.0)
        & (evaluated["final_calibration_95"] <= 1.0)
    )

    captured: dict[str, plt.Figure] = {}
    original_close = plt.close
    monkeypatch.setattr(
        plt, "close", lambda figure: captured.setdefault("figure", figure)
    )
    returned = plot_composition_evaluation(
        evaluated_path,
        plot_path,
        bootstrap_samples=20,
        figure_width=8.0,
        figure_height=3.0,
        title_font_size=14.0,
        axis_label_font_size=12.0,
        tick_label_font_size=10.0,
        legend_font_size=11.0,
        line_width=3.0,
        band_alpha=0.25,
        dpi=240,
    )
    figure = captured["figure"]
    assert len(figure.axes) == 3
    np.testing.assert_allclose(figure.get_size_inches(), np.array([8.0, 3.0]))
    assert [axis.get_title() for axis in figure.axes] == [
        "NRMSE",
        "KL Divergence",
        "NLPD",
    ]
    assert all(axis.title.get_fontsize() == 14.0 for axis in figure.axes)
    assert all(axis.xaxis.label.get_fontsize() == 12.0 for axis in figure.axes)
    assert all(
        label.get_fontsize() == 10.0
        for axis in figure.axes
        for label in axis.get_xticklabels() + axis.get_yticklabels()
    )
    assert all(
        line.get_linewidth() == 3.0 for axis in figure.axes for line in axis.lines
    )
    assert all(
        collection.get_alpha() == 0.25
        for axis in figure.axes
        for collection in axis.collections
    )
    assert figure._suptitle is None
    assert [text.get_text() for text in figure.legends[0].get_texts()] == [
        "aerial-only",
        "heterogeneous",
        "ground-only",
    ]
    assert all(text.get_fontsize() == 11.0 for text in figure.legends[0].get_texts())
    original_close(figure)
    assert returned == plot_path
    assert plot_path.read_bytes().startswith(b"\x89PNG\r\n\x1a\n")
    image = plt.imread(plot_path)
    assert image.shape[0] > 500
    assert image.shape[1] > 500


def test_composition_sweep_runs_with_online_hyperparameter_optimization(
    tmp_path: Path,
) -> None:
    with Path("configs/multifidelity_composition_smoke.yaml").open(
        encoding="utf-8"
    ) as stream:
        document = yaml.safe_load(stream)
    optimization = document["multifidelity"]["hyperparameter_optimization"]
    optimization["enabled"] = True
    optimization["fit_interval_updates"] = 1
    optimization["min_samples"] = 1
    optimization["num_restarts"] = 0
    config = tmp_path / "optimized_composition.yaml"
    with config.open("w", encoding="utf-8") as stream:
        yaml.safe_dump(document, stream)
    raw_path = tmp_path / "optimized_raw.npz"

    run_composition_sweep(
        config,
        raw_path,
        episodes=1,
        num_steps=2,
        aerial_counts=(1,),
    )

    metadata, values = load_archive(raw_path, expected_kind=RAW_ARCHIVE_KIND)
    assert metadata["hyperparameter_optimization"]["enabled"] is True
    assert np.any(values["posterior_hyperparameter_fit_performed"])


def test_named_hard_scenario_runs_evaluates_and_compares_with_easy(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    easy_raw = tmp_path / "easy_raw.npz"
    hard_raw = tmp_path / "hard_raw.npz"
    easy_evaluated = tmp_path / "easy_evaluated.npz"
    hard_evaluated = tmp_path / "hard_evaluated.npz"
    comparison = tmp_path / "scenario_comparison.png"

    run_composition_sweep(
        "configs/multifidelity_composition_smoke.yaml",
        easy_raw,
        episodes=1,
        scenario="easy_long",
    )
    run_composition_sweep(
        "configs/multifidelity_composition_smoke.yaml",
        hard_raw,
        episodes=1,
        scenario="hard_short",
    )
    easy_metadata, easy = load_archive(easy_raw, expected_kind=RAW_ARCHIVE_KIND)
    hard_metadata, hard = load_archive(hard_raw, expected_kind=RAW_ARCHIVE_KIND)

    assert easy_metadata["scenario"] == "easy_long"
    assert hard_metadata["scenario"] == "hard_short"
    assert easy_metadata["num_steps"] == 6
    assert hard_metadata["num_steps"] == 4
    assert hard_metadata["resolved_aerial_config"]["simulation"]["num_steps"] == 4
    assert hard_metadata["resolved_ground_config"]["simulation"]["num_steps"] == 4
    assert hard_metadata["resolved_ground_config"]["simulation"]["num_obstacles"] == 2
    assert (
        hard_metadata["resolved_ground_config"]["simulation"]["obstacles_radius"] == 1.0
    )
    assert easy["state_times"].shape == (7,)
    assert hard["state_times"].shape == (5,)
    assert easy["aerial_states"].shape[:4] == (3, 1, 7, 2)
    assert hard["aerial_states"].shape[:4] == (3, 1, 5, 2)
    assert np.all(np.sum(hard["map_grid"], axis=(-2, -1)) > 0)

    evaluate_composition_archive(easy_raw, easy_evaluated)
    evaluate_composition_archive(hard_raw, hard_evaluated)
    history_metrics: list[str] = []
    original_history = scenario_plot._plot_history
    original_subplots = scenario_plot.plt.subplots
    subplot_options: dict[str, object] = {}

    def record_history(*args, **kwargs) -> None:
        history_metrics.append(str(args[4]))
        original_history(*args, **kwargs)

    def record_subplots(*args, **kwargs):
        subplot_options.update(kwargs)
        return original_subplots(*args, **kwargs)

    monkeypatch.setattr(scenario_plot, "_plot_history", record_history)
    monkeypatch.setattr(scenario_plot.plt, "subplots", record_subplots)
    returned = scenario_plot.plot_scenario_comparison(
        easy_evaluated,
        hard_evaluated,
        comparison,
        bootstrap_samples=20,
    )

    assert returned == comparison
    assert history_metrics == ["nrmse", "kl", "nlpd", "nrmse", "kl", "nlpd"]
    assert subplot_options["sharey"] == "col"
    assert not subplot_options.get("sharex", False)
    assert comparison.read_bytes().startswith(b"\x89PNG\r\n\x1a\n")
    image = plt.imread(comparison)
    assert image.shape[0] > 500
    assert image.shape[1] > 800


def test_unknown_named_scenario_is_rejected(tmp_path: Path) -> None:
    with pytest.raises(ValueError, match="unknown scenario"):
        run_composition_sweep(
            "configs/multifidelity_composition_smoke.yaml",
            tmp_path / "raw.npz",
            episodes=1,
            scenario="not_declared",
        )


def test_configuration_without_scenarios_preserves_default_archive_contract(
    tmp_path: Path,
) -> None:
    with Path("configs/multifidelity_composition_smoke.yaml").open(
        encoding="utf-8"
    ) as stream:
        document = yaml.safe_load(stream)
    document["composition_sweep"].pop("default_scenario")
    document["composition_sweep"].pop("scenarios")
    config = tmp_path / "legacy_single_scenario.yaml"
    with config.open("w", encoding="utf-8") as stream:
        yaml.safe_dump(document, stream)
    raw_path = tmp_path / "raw.npz"

    run_composition_sweep(
        config,
        raw_path,
        episodes=1,
        num_steps=4,
        aerial_counts=(1,),
    )
    metadata, values = load_archive(raw_path, expected_kind=RAW_ARCHIVE_KIND)

    assert metadata["scenario"] == "default"
    assert metadata["scenario_parameters"] == {
        "num_steps": 4,
        "num_obstacles": 1,
        "obstacles_radius": 1.0,
    }
    assert values["composition_names"].tolist() == ["A1/G1"]


def test_invalid_composition_or_budget_is_rejected() -> None:
    with pytest.raises(ValueError, match="sum to a positive team size"):
        allocate_retention_caps(10, 0, 0)
    with pytest.raises(ValueError, match="total_retained_samples"):
        allocate_retention_caps(0, 1, 1)
