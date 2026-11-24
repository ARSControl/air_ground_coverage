"""Contracts for the paired full-visibility three-method comparison."""

from __future__ import annotations

import os
from pathlib import Path
import subprocess
import sys

import numpy as np
import yaml

from evaluation.comparison_io import (
    EGERSTEDT_COMPARISON_RAW_ARCHIVE_KIND,
    MULTIFIDELITY_COMPARISON_RAW_ARCHIVE_KIND,
    ZHANG_COMPARISON_RAW_ARCHIVE_KIND,
    load_archive,
)
from evaluation.run_full_visibility_comparison_pipeline import (
    run_full_visibility_comparison_pipeline,
)


def test_full_visibility_pipeline_resolves_and_runs_all_three_methods(
    tmp_path: Path,
) -> None:
    result = run_full_visibility_comparison_pipeline(
        "configs/baseline_comparison_a3_g7.yaml",
        "configs/zhang_comparison_smoke.yaml",
        tmp_path / "comparison",
        episodes=1,
        num_steps=2,
        bootstrap_samples=20,
        episode=0,
        dpi=72,
        progress=False,
    )

    with result.resolved_config.open(encoding="utf-8") as stream:
        config = yaml.safe_load(stream)
    diagonal = float(np.hypot(*config["map"]["size"]))
    assert config["aerial"]["sensor"]["fov_depth"] >= diagonal
    assert config["ground"]["sensor"]["fov_depth"] >= diagonal
    assert config["aerial"]["sensor"]["fov_degrees"] == 360.0
    assert config["ground"]["sensor"]["fov_degrees"] == 360.0

    multifidelity_metadata, multifidelity = load_archive(
        result.multifidelity_raw,
        expected_kind=MULTIFIDELITY_COMPARISON_RAW_ARCHIVE_KIND,
    )
    rudolph_metadata, rudolph = load_archive(
        result.rudolph_raw,
        expected_kind=EGERSTEDT_COMPARISON_RAW_ARCHIVE_KIND,
    )
    zhang_metadata, _ = load_archive(
        result.zhang_raw,
        expected_kind=ZHANG_COMPARISON_RAW_ARCHIVE_KIND,
    )
    assert multifidelity_metadata["num_steps"] == 2
    assert rudolph_metadata["num_steps"] == 2
    assert zhang_metadata["num_steps"] == 2
    assert float(multifidelity["aerial_sensing_range"]) >= diagonal
    assert float(multifidelity["ground_sensing_range"]) >= diagonal
    assert rudolph_metadata["aerial_sensing"]["covers_complete_domain"] is True
    assert float(rudolph["ground_sensing_range"]) >= diagonal
    assert result.evaluated.is_file()
    assert result.metrics_plot.is_file()
    assert result.trajectory_plot.is_file()


def test_full_visibility_pipeline_cli_supports_duration_override(
    tmp_path: Path,
) -> None:
    environment = os.environ.copy()
    environment["MPLCONFIGDIR"] = str(tmp_path / "mplconfig")
    completed = subprocess.run(
        [
            sys.executable,
            "evaluation/run_full_visibility_comparison_pipeline.py",
            "--help",
        ],
        cwd=Path.cwd(),
        env=environment,
        capture_output=True,
        text=True,
        check=False,
    )
    assert completed.returncode == 0, completed.stderr
    assert "--num-steps" in completed.stdout
    assert "--full-visibility-range" in completed.stdout
