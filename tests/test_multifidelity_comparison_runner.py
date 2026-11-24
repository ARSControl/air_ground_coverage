"""Tests for the proposed-method baseline-comparison runner."""

from __future__ import annotations

import os
from pathlib import Path
import subprocess
import sys

import numpy as np

from evaluation.comparison_io import (
    MULTIFIDELITY_COMPARISON_RAW_ARCHIVE_KIND,
    load_archive,
)
from evaluation.run_multifidelity_comparison import run_multifidelity_comparison


def test_comparison_runner_saves_a_replayable_metric_free_scenario(
    tmp_path: Path,
) -> None:
    destination = tmp_path / "comparison_raw.npz"
    progress: list[tuple[int, int, str]] = []

    returned = run_multifidelity_comparison(
        "configs/multifidelity_ablation_smoke.yaml",
        destination,
        episodes=1,
        num_steps=3,
        progress_callback=lambda completed, total, label: progress.append(
            (completed, total, label)
        ),
    )

    assert returned == destination
    metadata, values = load_archive(
        destination, expected_kind=MULTIFIDELITY_COMPARISON_RAW_ARCHIVE_KIND
    )
    assert metadata["method"] == "multifidelity"
    assert metadata["scenario_contract"]["baseline_must_reuse_saved_truth"] is True
    assert values["seeds"].shape == (1,)
    assert values["state_times"].shape == (4,)
    assert values["ground_states"].shape[:2] == (1, 4)
    assert values["aerial_states"].shape[:2] == (1, 4)
    np.testing.assert_array_equal(
        values["initial_ground_states"], values["ground_states"][:, 0]
    )
    np.testing.assert_array_equal(
        values["initial_aerial_states"], values["aerial_states"][:, 0]
    )
    assert values["truth_density"].shape[0] == 1
    assert float(values["aerial_sensing_range"]) > 0.0
    assert float(values["ground_sensing_range"]) > 0.0
    assert values["posterior_mean"].shape == values["posterior_variance"].shape
    assert "coverage" not in values
    assert "kl" not in values
    assert progress[0][0] == 0
    assert progress[-1][:2] == (3, 3)


def test_comparison_runner_cli_supports_direct_execution(tmp_path: Path) -> None:
    environment = os.environ.copy()
    environment["MPLCONFIGDIR"] = str(tmp_path / "mplconfig")
    completed = subprocess.run(
        [sys.executable, "evaluation/run_multifidelity_comparison.py", "--help"],
        cwd=Path.cwd(),
        env=environment,
        capture_output=True,
        text=True,
        check=False,
    )
    assert completed.returncode == 0, completed.stderr
    assert "usage:" in completed.stdout
