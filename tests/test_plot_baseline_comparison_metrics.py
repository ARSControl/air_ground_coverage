"""Tests for plots generated from evaluated baseline-comparison metrics."""

from __future__ import annotations

import os
from pathlib import Path
import subprocess
import sys

import matplotlib.pyplot as plt

from evaluation.evaluate_baseline_comparison import evaluate_baseline_comparison
from evaluation.plot_baseline_comparison_metrics import (
    plot_baseline_comparison_metrics,
)
from evaluation.run_egerstedt_comparison import run_egerstedt_comparison
from evaluation.run_multifidelity_comparison import run_multifidelity_comparison


def test_metric_plotter_writes_coverage_plot_from_evaluated_archive(
    tmp_path: Path,
) -> None:
    proposed_path = tmp_path / "multifidelity" / "raw.npz"
    baseline_path = tmp_path / "egerstedt" / "raw.npz"
    evaluated_path = tmp_path / "evaluated.npz"
    output_path = tmp_path / "coverage_metrics.png"
    run_multifidelity_comparison(
        "configs/multifidelity_ablation_smoke.yaml",
        proposed_path,
        episodes=1,
        num_steps=3,
    )
    run_egerstedt_comparison(proposed_path, baseline_path)
    evaluate_baseline_comparison(proposed_path, baseline_path, evaluated_path)

    returned = plot_baseline_comparison_metrics(evaluated_path, output_path)

    assert returned == output_path
    image = plt.imread(output_path)
    assert image.shape[0] > 500
    assert image.shape[1] > 1000

    cli_evaluated_path = tmp_path / "cli" / "evaluated.npz"
    completed = subprocess.run(
        [
            sys.executable,
            "evaluation/evaluate_baseline_comparison.py",
            "--multifidelity",
            str(proposed_path),
            "--egerstedt",
            str(baseline_path),
            "--output",
            str(cli_evaluated_path),
            "--no-progress",
        ],
        cwd=Path.cwd(),
        capture_output=True,
        text=True,
        check=False,
    )
    assert completed.returncode == 0, completed.stderr
    assert (cli_evaluated_path.parent / "coverage_metrics.png").is_file()
    assert "baseline_metrics_plot=" in completed.stdout


def test_metric_plotter_cli_supports_direct_execution(tmp_path: Path) -> None:
    environment = os.environ.copy()
    environment["MPLCONFIGDIR"] = str(tmp_path / "mplconfig")
    completed = subprocess.run(
        [
            sys.executable,
            "evaluation/plot_baseline_comparison_metrics.py",
            "--help",
        ],
        cwd=Path.cwd(),
        env=environment,
        capture_output=True,
        text=True,
        check=False,
    )
    assert completed.returncode == 0, completed.stderr
    assert "usage:" in completed.stdout
