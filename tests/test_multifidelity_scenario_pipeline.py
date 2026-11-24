"""Tests for the one-command optimized scenario-comparison pipeline."""

from __future__ import annotations

import os
from pathlib import Path
import subprocess
import sys

import numpy as np
import pytest

import evaluation.run_multifidelity_scenario_pipeline as scenario_pipeline
from evaluation.multifidelity_composition_io import (
    EVALUATED_ARCHIVE_KIND,
    RAW_ARCHIVE_KIND,
    load_archive,
)
from evaluation.run_multifidelity_scenario_pipeline import run_scenario_pipeline


def test_pipeline_cli_supports_direct_execution(tmp_path: Path) -> None:
    environment = os.environ.copy()
    environment["MPLCONFIGDIR"] = str(tmp_path / "mplconfig")
    completed = subprocess.run(
        [
            sys.executable,
            "evaluation/run_multifidelity_scenario_pipeline.py",
            "--help",
        ],
        cwd=Path.cwd(),
        env=environment,
        capture_output=True,
        text=True,
        check=False,
    )

    assert completed.returncode == 0, completed.stderr
    assert "--composition" in completed.stdout
    assert "--episode" in completed.stdout
    assert "--reuse-raw" in completed.stdout
    assert "--scenario" in completed.stdout
    assert "--all-scenarios" in completed.stdout


def test_pipeline_defaults_to_easy_long_only(tmp_path: Path) -> None:
    result = run_scenario_pipeline(
        "configs/multifidelity_composition_smoke.yaml",
        tmp_path / "easy_pipeline",
        composition="A1/G1",
        episode=0,
        episodes=1,
        bootstrap_samples=10,
        progress=False,
    )

    assert tuple(artifact.scenario for artifact in result.scenarios) == ("easy_long",)
    assert result.comparison_metrics_plot is None
    artifact = result.scenarios[0]
    assert artifact.raw_archive.is_file()
    assert artifact.evaluated_archive.is_file()
    assert artifact.metrics_plot.is_file()
    assert artifact.trajectory_plot.is_file()
    raw_metadata, _ = load_archive(artifact.raw_archive, expected_kind=RAW_ARCHIVE_KIND)
    evaluated_metadata, _ = load_archive(
        artifact.evaluated_archive, expected_kind=EVALUATED_ARCHIVE_KIND
    )
    assert raw_metadata["aerial_ergodic_control"] == {
        "mode": "decentralized",
        "neighbor_weighting": "hard",
        "communication_range": 3.0,
    }
    assert (
        evaluated_metadata["aerial_ergodic_control"]
        == raw_metadata["aerial_ergodic_control"]
    )


def test_pipeline_runs_evaluates_and_plots_every_declared_scenario(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    result = run_scenario_pipeline(
        "configs/multifidelity_composition_smoke.yaml",
        tmp_path / "pipeline",
        composition="A1/G1",
        episode=0,
        episodes=1,
        bootstrap_samples=10,
        progress=False,
        all_scenarios=True,
    )

    assert tuple(artifact.scenario for artifact in result.scenarios) == (
        "easy_long",
        "hard_short",
    )
    for artifact in result.scenarios:
        assert artifact.raw_archive.is_file()
        assert artifact.evaluated_archive.is_file()
        assert artifact.metrics_plot.read_bytes().startswith(b"\x89PNG\r\n\x1a\n")
        assert artifact.trajectory_plot.read_bytes().startswith(b"\x89PNG\r\n\x1a\n")
        raw_metadata, raw = load_archive(
            artifact.raw_archive, expected_kind=RAW_ARCHIVE_KIND
        )
        evaluated_metadata, evaluated = load_archive(
            artifact.evaluated_archive, expected_kind=EVALUATED_ARCHIVE_KIND
        )
        assert raw_metadata["scenario"] == artifact.scenario
        assert raw_metadata["hyperparameter_optimization"]["enabled"] is True
        assert raw_metadata["aerial_ergodic_control"]["mode"] == "decentralized"
        assert evaluated_metadata["hyperparameter_optimization"]["enabled"] is True
        assert evaluated_metadata["aerial_ergodic_control"]["mode"] == ("decentralized")
        assert np.all(np.isfinite(evaluated["nlpd"]))
        assert np.all(np.isfinite(evaluated["final_nlpd"]))
        assert np.any(raw["posterior_hyperparameter_fit_performed"])
        np.testing.assert_array_equal(
            evaluated["posterior_hyperparameter_fit_performed"],
            raw["posterior_hyperparameter_fit_performed"],
        )

    assert result.comparison_metrics_plot.is_file()
    assert result.comparison_metrics_plot.read_bytes().startswith(b"\x89PNG\r\n\x1a\n")

    def fail_if_simulation_runs(*args, **kwargs):
        raise AssertionError("reuse_raw must not rerun the simulation")

    monkeypatch.setattr(
        scenario_pipeline, "run_composition_sweep", fail_if_simulation_runs
    )
    reused = run_scenario_pipeline(
        "configs/multifidelity_composition_smoke.yaml",
        tmp_path / "pipeline",
        composition="A1/G1",
        episode=0,
        episodes=1,
        bootstrap_samples=10,
        progress=False,
        reuse_raw=True,
        all_scenarios=True,
    )
    assert reused.comparison_metrics_plot.is_file()
