"""Tests for separate, paired method trajectory plots."""

from __future__ import annotations

import os
from pathlib import Path
import subprocess
import sys

import matplotlib.pyplot as plt

from evaluation.plot_baseline_comparison import plot_baseline_comparison
from evaluation.run_egerstedt_comparison import run_egerstedt_comparison
from evaluation.run_multifidelity_comparison import run_multifidelity_comparison


def test_plotter_writes_one_comparable_plot_per_method(tmp_path: Path) -> None:
    proposed_path = tmp_path / "multifidelity" / "raw.npz"
    baseline_path = tmp_path / "egerstedt" / "raw.npz"
    run_multifidelity_comparison(
        "configs/multifidelity_ablation_smoke.yaml",
        proposed_path,
        episodes=1,
        num_steps=3,
    )
    run_egerstedt_comparison(proposed_path, baseline_path)

    proposed_plot, baseline_plot = plot_baseline_comparison(
        proposed_path,
        baseline_path,
        output_root=tmp_path / "plots",
        episode=0,
    )

    assert proposed_plot == (
        tmp_path / "plots" / "multifidelity" / "trajectories_episode_000.png"
    )
    assert baseline_plot == (
        tmp_path / "plots" / "egerstedt" / "trajectories_episode_000.png"
    )
    proposed_image = plt.imread(proposed_plot)
    baseline_image = plt.imread(baseline_plot)
    assert proposed_image.shape == baseline_image.shape
    assert proposed_image.shape[0] > 500
    assert proposed_image.shape[1] > 500


def test_plotter_cli_supports_direct_execution(tmp_path: Path) -> None:
    environment = os.environ.copy()
    environment["MPLCONFIGDIR"] = str(tmp_path / "mplconfig")
    completed = subprocess.run(
        [sys.executable, "evaluation/plot_baseline_comparison.py", "--help"],
        cwd=Path.cwd(),
        env=environment,
        capture_output=True,
        text=True,
        check=False,
    )
    assert completed.returncode == 0, completed.stderr
    assert "usage:" in completed.stdout
