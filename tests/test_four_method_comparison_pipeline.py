"""Contracts for the paired four-condition publication comparison."""

from __future__ import annotations

from pathlib import Path
import subprocess
import sys

import matplotlib.pyplot as plt
import numpy as np
import pytest
import yaml

import evaluation.plot_four_method_comparison as metric_plotter
import evaluation.plot_four_method_trajectories as trajectory_plotter
from evaluation.comparison_io import (
    EGERSTEDT_COMPARISON_RAW_ARCHIVE_KIND,
    FOUR_METHOD_COMPARISON_EVALUATED_ARCHIVE_KIND,
    MULTIFIDELITY_COMPARISON_RAW_ARCHIVE_KIND,
    load_archive,
    scenario_fingerprint,
)
from evaluation.run_four_method_comparison_pipeline import (
    DEFAULT_EGERSTEDT_FULL_RANGE,
    run_four_method_comparison_pipeline,
)


def test_publication_protocol_keeps_proposed_aerial_sensing_limited() -> None:
    with Path("configs/baseline_comparison_a3_g7.yaml").open(
        encoding="utf-8"
    ) as stream:
        document = yaml.safe_load(stream)
    assert document["aerial"]["sensor"]["fov_degrees"] == 360.0
    assert document["aerial"]["sensor"]["fov_depth"] == 10.0
    assert document["ground"]["sensor"]["fov_depth"] == 5.0
    assert DEFAULT_EGERSTEDT_FULL_RANGE == 75.0


def test_four_method_pipeline_cli_declares_full_range_egerstedt() -> None:
    completed = subprocess.run(
        [sys.executable, "evaluation/run_four_method_comparison_pipeline.py", "--help"],
        cwd=Path.cwd(),
        capture_output=True,
        text=True,
        check=False,
    )
    assert completed.returncode == 0, completed.stderr
    assert "--egerstedt-full-range" in completed.stdout
    assert "--zhang-config" in completed.stdout
    assert "--episode EPISODE" in completed.stdout
    assert "--reuse-raw" in completed.stdout


def test_four_method_pipeline_is_paired_and_plots_only_requested_metrics(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    config = _comparison_smoke_config(tmp_path)
    result = run_four_method_comparison_pipeline(
        config,
        "configs/zhang_comparison_smoke.yaml",
        tmp_path / "four_methods",
        episodes=1,
        num_steps=8,
        egerstedt_full_range=75.0,
        bootstrap_samples=20,
        dpi=100,
        progress=False,
    )

    assert result.multifidelity_raw.is_file()
    assert result.egerstedt_lr_raw.is_file()
    assert result.egerstedt_full_raw.is_file()
    assert result.zhang_raw.is_file()
    assert result.evaluated.is_file()
    assert result.metrics_plot.is_file()
    assert result.trajectory_plot is None
    assert result.metrics_plot.name == "coverage_locational_cost.png"
    assert result.metrics_plot.stat().st_size > 10_000
    assert not (result.metrics_plot.parent / "trajectories_episode_000.png").exists()

    captured: list[plt.Figure] = []
    original_close = plt.close
    monkeypatch.setattr(plt, "close", lambda figure: captured.append(figure))
    with_trajectory = run_four_method_comparison_pipeline(
        config,
        "configs/zhang_comparison_smoke.yaml",
        tmp_path / "four_methods",
        episodes=1,
        num_steps=8,
        egerstedt_full_range=75.0,
        bootstrap_samples=20,
        episode=0,
        dpi=100,
        progress=False,
        reuse_raw=True,
    )
    assert with_trajectory.trajectory_plot is not None
    assert with_trajectory.trajectory_plot.is_file()
    assert with_trajectory.trajectory_plot.name == "trajectories_episode_000.png"
    assert with_trajectory.trajectory_plot.stat().st_size > 10_000
    metric_figure, trajectory_figure = captured
    np.testing.assert_allclose(
        metric_figure.get_size_inches(),
        np.array(
            [
                metric_plotter.DEFAULT_FIGURE_WIDTH,
                metric_plotter.DEFAULT_FIGURE_HEIGHT,
            ]
        ),
    )
    assert len(metric_figure.axes) == 2
    assert (
        metric_figure.axes[0].get_position().x0
        < metric_figure.axes[1].get_position().x0
    )
    assert metric_figure._suptitle is None
    assert [axis.get_title() for axis in metric_figure.axes] == [
        r"$\mathcal{E}$",
        r"$\mathcal{L}$",
    ]
    assert all(axis.get_ylabel() == "" for axis in metric_figure.axes)
    assert len(metric_figure.legends) == 1
    np.testing.assert_allclose(
        trajectory_figure.get_size_inches(),
        np.array(
            [
                trajectory_plotter.DEFAULT_FIGURE_WIDTH,
                trajectory_plotter.DEFAULT_FIGURE_HEIGHT,
            ]
        ),
    )
    assert len(trajectory_figure.axes) == 4
    assert [axis.get_title() for axis in trajectory_figure.axes] == [
        "Proposed",
        "Rudolph [18] - LR",
        "Rudolph [18]",
        "Zhang [19]",
    ]
    assert all(
        axis.images[0].get_cmap().name == "Greys" for axis in trajectory_figure.axes
    )
    assert all(
        trajectory_plotter.AERIAL_COLOR in {line.get_color() for line in axis.lines}
        and trajectory_plotter.GROUND_COLOR in {line.get_color() for line in axis.lines}
        for axis in trajectory_figure.axes
    )
    assert trajectory_figure.legends == []
    assert trajectory_figure._suptitle is None
    for figure in captured:
        original_close(figure)

    source_metadata, source = load_archive(
        result.multifidelity_raw,
        expected_kind=MULTIFIDELITY_COMPARISON_RAW_ARCHIVE_KIND,
    )
    lr_metadata, limited = load_archive(
        result.egerstedt_lr_raw,
        expected_kind=EGERSTEDT_COMPARISON_RAW_ARCHIVE_KIND,
    )
    full_metadata, full = load_archive(
        result.egerstedt_full_raw,
        expected_kind=EGERSTEDT_COMPARISON_RAW_ARCHIVE_KIND,
    )
    assert scenario_fingerprint(limited) == source_metadata["scenario_fingerprint"]
    assert scenario_fingerprint(full) == source_metadata["scenario_fingerprint"]
    assert float(source["aerial_sensing_range"]) == float(
        limited["effective_aerial_sensing_range"]
    )
    assert float(full["effective_aerial_sensing_range"]) == 75.0
    assert lr_metadata["aerial_sensing"]["overridden"] is False
    assert full_metadata["aerial_sensing"]["covers_complete_domain"] is True

    metadata, values = load_archive(
        result.evaluated,
        expected_kind=FOUR_METHOD_COMPARISON_EVALUATED_ARCHIVE_KIND,
    )
    assert metadata["methods"] == [
        "multifidelity_lr",
        "egerstedt_lr",
        "egerstedt_full",
        "zhang_full",
    ]
    assert metadata["final_plot_metrics"] == [
        "footprint_normalized_coverage",
        "locational_cost",
    ]
    assert metadata["zhang_variant"]["mode"] == "full_cell"
    assert values["coverage"].shape == (4, 1, 9)
    assert values["locational_cost"].shape == (4, 1, 9)
    assert values["coverage_history_ci"].shape == (4, 9, 2)
    assert values["locational_cost_history_ci"].shape == (4, 9, 2)
    np.testing.assert_allclose(
        values["effective_aerial_sensing_ranges"][:3],
        (float(source["aerial_sensing_range"]),) * 2 + (75.0,),
    )
    assert np.isinf(values["effective_aerial_sensing_ranges"][3])


def _comparison_smoke_config(tmp_path: Path) -> Path:
    with Path("configs/multifidelity_ablation_smoke.yaml").open(
        encoding="utf-8"
    ) as stream:
        document = yaml.safe_load(stream)
    document["aerial"]["simulation"]["num_agents"] = 2
    document["ground"]["simulation"]["num_agents"] = 3
    document["ground"]["simulation"]["num_obstacles"] = 0
    path = tmp_path / "comparison_smoke.yaml"
    path.write_text(yaml.safe_dump(document, sort_keys=False), encoding="utf-8")
    return path


def test_four_method_pipeline_noisy_baselines_flow_through_to_archives(
    tmp_path: Path,
) -> None:
    config = _comparison_smoke_config(tmp_path)
    result = run_four_method_comparison_pipeline(
        config,
        "configs/zhang_comparison_smoke.yaml",
        tmp_path / "noisy_four_methods",
        episodes=1,
        num_steps=8,
        egerstedt_full_range=75.0,
        baseline_measurements="noisy",
        bootstrap_samples=20,
        dpi=100,
        progress=False,
    )
    for path in (result.egerstedt_lr_raw, result.egerstedt_full_raw):
        metadata, _ = load_archive(path, expected_kind=EGERSTEDT_COMPARISON_RAW_ARCHIVE_KIND)
        assert metadata["measurement_model"] == "noisy"
    evaluated_metadata, _ = load_archive(
        result.evaluated, expected_kind=FOUR_METHOD_COMPARISON_EVALUATED_ARCHIVE_KIND
    )
    regimes = evaluated_metadata["information_regimes"]
    assert "oracle" not in regimes["egerstedt_full"]
    assert "additive measurement noise" in regimes["egerstedt_full"]
    assert "additive measurement noise" in regimes["zhang_full"]
    with pytest.raises(ValueError, match="baseline_measurements"):
        run_four_method_comparison_pipeline(
            config, "configs/zhang_comparison_smoke.yaml", tmp_path / "bad",
            baseline_measurements="mystery", progress=False,
        )


def test_four_method_pipeline_cli_declares_baseline_measurements() -> None:
    completed = subprocess.run(
        [sys.executable, "evaluation/run_four_method_comparison_pipeline.py", "--help"],
        cwd=Path.cwd(), capture_output=True, text=True, check=False,
    )
    assert "--baseline-measurements" in completed.stdout


def test_trajectory_plot_can_be_truncated_and_read_proposed_archive_elsewhere(
    tmp_path: Path,
) -> None:
    config = _comparison_smoke_config(tmp_path)
    result = run_four_method_comparison_pipeline(
        config, "configs/zhang_comparison_smoke.yaml", tmp_path / "full",
        episodes=1, num_steps=8, bootstrap_samples=20, dpi=100, progress=False,
    )
    output = trajectory_plotter.plot_four_method_trajectories(
        tmp_path / "full", tmp_path / "short.png", episode=0, dpi=100,
        duration=0.5, proposed_directory=result.multifidelity_raw.parent.parent,
    )
    assert output.is_file() and output.stat().st_size > 5_000
    bare = trajectory_plotter.plot_four_method_trajectories(
        tmp_path / "full", tmp_path / "bare.png", episode=0, dpi=100,
        show_aerial_footprints=False,
    )
    assert bare.is_file()
    with pytest.raises(ValueError, match="exceeds"):
        trajectory_plotter.plot_four_method_trajectories(
            tmp_path / "full", tmp_path / "bad.png", episode=0, duration=1e6
        )
