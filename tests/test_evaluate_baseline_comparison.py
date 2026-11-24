"""Tests for offline paired baseline-comparison metrics."""

from __future__ import annotations

import os
from pathlib import Path
import subprocess
import sys

import numpy as np
import pytest

from evaluation.comparison_io import (
    BASELINE_COMPARISON_EVALUATED_ARCHIVE_KIND,
    EGERSTEDT_COMPARISON_RAW_ARCHIVE_KIND,
    load_archive,
    save_archive,
)
from evaluation.evaluate_baseline_comparison import evaluate_baseline_comparison
from evaluation.multifidelity_metrics import covered_probability_mass
from evaluation.run_egerstedt_comparison import run_egerstedt_comparison
from evaluation.run_multifidelity_comparison import run_multifidelity_comparison


def test_paired_evaluator_saves_common_coverage_and_runtime_metrics(
    tmp_path: Path,
) -> None:
    proposed_path = tmp_path / "multifidelity" / "raw.npz"
    baseline_path = tmp_path / "egerstedt" / "raw.npz"
    evaluated_path = tmp_path / "evaluated.npz"
    run_multifidelity_comparison(
        "configs/multifidelity_ablation_smoke.yaml",
        proposed_path,
        episodes=1,
        num_steps=3,
    )
    run_egerstedt_comparison(proposed_path, baseline_path)
    progress: list[tuple[int, int, str]] = []

    returned = evaluate_baseline_comparison(
        proposed_path,
        baseline_path,
        evaluated_path,
        progress_callback=lambda completed, total, label: progress.append(
            (completed, total, label)
        ),
    )

    assert returned == evaluated_path
    metadata, values = load_archive(
        evaluated_path,
        expected_kind=BASELINE_COMPARISON_EVALUATED_ARCHIVE_KIND,
    )
    assert metadata["methods"] == ["multifidelity", "egerstedt"]
    assert metadata["comparable_metrics"]["coverage"] is True
    assert metadata["comparable_metrics"]["runtime"] is True
    assert metadata["comparable_metrics"]["kl"] is False
    assert metadata["computed_metrics"] == [
        "covered_probability_mass",
        "coverage",
        "runtime_total",
    ]
    np.testing.assert_array_equal(
        values["method_names"], np.asarray(["multifidelity", "egerstedt"])
    )
    assert values["coverage"].shape == (2, 1, 4)
    assert values["covered_probability_mass"].shape == (2, 1, 4)
    assert values["runtime_total"].shape == (2, 1, 3)
    assert values["runtime_statistics"].shape == (2, 1, 4)
    assert np.all((values["coverage"] >= 0.0) & (values["coverage"] <= 1.0))
    assert np.all(
        values["covered_probability_mass"]
        <= values["coverage_oracle_mass"][:, :, None] + 1.0e-9
    )
    np.testing.assert_allclose(values["final_coverage"], values["coverage"][:, :, -1])
    np.testing.assert_allclose(
        values["time_average_coverage"],
        np.trapezoid(values["coverage"], values["state_times"], axis=2)
        / values["state_times"][-1],
    )
    assert np.all(values["runtime_total"] >= 0.0)
    assert "ground_states" not in values
    assert progress[0][0] == 0
    assert progress[-1][:2] == (10, 10)

    _, baseline = load_archive(
        baseline_path,
        expected_kind=EGERSTEDT_COMPARISON_RAW_ARCHIVE_KIND,
    )
    initial_positions = baseline["ground_positions"][0, 0]
    initial_states = np.column_stack(
        (initial_positions, np.zeros(initial_positions.shape[0]))
    )
    expected_mass = covered_probability_mass(
        baseline["query_points"],
        baseline["truth_density"][0],
        baseline["integration_weights"],
        initial_states,
        fov_degrees=float(baseline["ground_fov_degrees"]),
        sensing_range=float(baseline["ground_sensing_range"]),
    )
    assert values["covered_probability_mass"][1, 0, 0] == expected_mass


def test_paired_evaluator_cli_supports_direct_execution(tmp_path: Path) -> None:
    environment = os.environ.copy()
    environment["MPLCONFIGDIR"] = str(tmp_path / "mplconfig")
    completed = subprocess.run(
        [sys.executable, "evaluation/evaluate_baseline_comparison.py", "--help"],
        cwd=Path.cwd(),
        env=environment,
        capture_output=True,
        text=True,
        check=False,
    )
    assert completed.returncode == 0, completed.stderr
    assert "usage" in completed.stdout


def test_paired_evaluator_rejects_changed_scenario_data(tmp_path: Path) -> None:
    proposed_path = tmp_path / "multifidelity.npz"
    baseline_path = tmp_path / "egerstedt.npz"
    changed_path = tmp_path / "changed-egerstedt.npz"
    run_multifidelity_comparison(
        "configs/multifidelity_ablation_smoke.yaml",
        proposed_path,
        episodes=1,
        num_steps=1,
    )
    run_egerstedt_comparison(proposed_path, baseline_path)
    metadata, values = load_archive(
        baseline_path,
        expected_kind=EGERSTEDT_COMPARISON_RAW_ARCHIVE_KIND,
    )
    values["truth_density"][0, 0] += 1.0e-6
    save_archive(
        changed_path,
        kind=EGERSTEDT_COMPARISON_RAW_ARCHIVE_KIND,
        metadata=metadata,
        arrays=values,
    )

    with pytest.raises(ValueError, match="same paired scenario"):
        evaluate_baseline_comparison(
            proposed_path,
            changed_path,
            tmp_path / "evaluated.npz",
        )
