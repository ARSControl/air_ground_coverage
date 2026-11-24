"""Tests for the separate Egerstedt baseline-comparison runner."""

from __future__ import annotations

import os
from pathlib import Path
import subprocess
import sys

import numpy as np

from evaluation.comparison_io import (
    EGERSTEDT_COMPARISON_RAW_ARCHIVE_KIND,
    MULTIFIDELITY_COMPARISON_RAW_ARCHIVE_KIND,
    load_archive,
    scenario_fingerprint,
)
from evaluation.run_egerstedt_comparison import run_egerstedt_comparison
from evaluation.run_multifidelity_comparison import (
    parse_args as parse_multifidelity_args,
    run_multifidelity_comparison,
)


def test_method_runners_use_separate_default_output_folders(monkeypatch) -> None:
    monkeypatch.setattr(sys, "argv", ["run_multifidelity_comparison.py"])
    arguments = parse_multifidelity_args()
    assert arguments.output == Path("output/baseline_comparison/multifidelity/raw.npz")


def test_egerstedt_runner_reuses_scenario_and_saves_separate_results(
    tmp_path: Path,
) -> None:
    multifidelity_path = tmp_path / "multifidelity" / "raw.npz"
    egerstedt_path = tmp_path / "egerstedt" / "raw.npz"
    run_multifidelity_comparison(
        "configs/multifidelity_ablation_smoke.yaml",
        multifidelity_path,
        episodes=1,
        num_steps=3,
    )
    progress: list[tuple[int, int, str]] = []
    returned = run_egerstedt_comparison(
        multifidelity_path,
        egerstedt_path,
        progress_callback=lambda completed, total, label: progress.append(
            (completed, total, label)
        ),
    )

    assert returned == egerstedt_path
    source_metadata, source = load_archive(
        multifidelity_path,
        expected_kind=MULTIFIDELITY_COMPARISON_RAW_ARCHIVE_KIND,
    )
    metadata, result = load_archive(
        egerstedt_path,
        expected_kind=EGERSTEDT_COMPARISON_RAW_ARCHIVE_KIND,
    )
    assert metadata["method"] == "egerstedt"
    assert metadata["scenario_fingerprint"] == source_metadata["scenario_fingerprint"]
    assert metadata["scenario_fingerprint"] == scenario_fingerprint(source)
    assert metadata["scenario_fingerprint"] == scenario_fingerprint(result)
    np.testing.assert_array_equal(result["seeds"], source["seeds"])
    np.testing.assert_array_equal(result["truth_density"], source["truth_density"])
    np.testing.assert_array_equal(
        result["initial_ground_positions"], source["initial_ground_states"][:, :, :2]
    )
    np.testing.assert_array_equal(
        result["initial_aerial_positions"], source["initial_aerial_states"][:, :, :2]
    )
    assert result["ground_positions"].shape[:2] == (1, 4)
    assert result["aerial_positions"].shape[:2] == (1, 4)
    assert result["locational_cost"].shape == (1, 3)
    assert result["sigma"].shape == (1, 3, source["initial_aerial_states"].shape[1])
    assert float(result["ground_fov_degrees"]) == 360.0
    assert "posterior_mean" not in result
    assert progress[0][0] == 0
    assert progress[-1][:2] == (3, 3)


def test_egerstedt_cli_supports_direct_execution(tmp_path: Path) -> None:
    environment = os.environ.copy()
    environment["MPLCONFIGDIR"] = str(tmp_path / "mplconfig")
    completed = subprocess.run(
        [sys.executable, "evaluation/run_egerstedt_comparison.py", "--help"],
        cwd=Path.cwd(),
        env=environment,
        capture_output=True,
        text=True,
        check=False,
    )
    assert completed.returncode == 0, completed.stderr
    assert "usage:" in completed.stdout
    assert "--aerial-sensing-range" in completed.stdout


def test_egerstedt_range_override_preserves_the_paired_scenario(
    tmp_path: Path,
) -> None:
    scenario_path = tmp_path / "multifidelity" / "raw.npz"
    limited_path = tmp_path / "egerstedt_lr" / "raw.npz"
    full_path = tmp_path / "egerstedt_full" / "raw.npz"
    run_multifidelity_comparison(
        "configs/multifidelity_ablation_smoke.yaml",
        scenario_path,
        episodes=1,
        num_steps=3,
    )

    run_egerstedt_comparison(scenario_path, limited_path)
    run_egerstedt_comparison(
        scenario_path,
        full_path,
        aerial_sensing_range=75.0,
    )

    source_metadata, source = load_archive(
        scenario_path,
        expected_kind=MULTIFIDELITY_COMPARISON_RAW_ARCHIVE_KIND,
    )
    limited_metadata, limited = load_archive(
        limited_path,
        expected_kind=EGERSTEDT_COMPARISON_RAW_ARCHIVE_KIND,
    )
    full_metadata, full = load_archive(
        full_path,
        expected_kind=EGERSTEDT_COMPARISON_RAW_ARCHIVE_KIND,
    )
    scenario_range = float(source["aerial_sensing_range"])
    assert scenario_fingerprint(limited) == source_metadata["scenario_fingerprint"]
    assert scenario_fingerprint(full) == source_metadata["scenario_fingerprint"]
    assert float(limited["aerial_sensing_range"]) == scenario_range
    assert float(full["aerial_sensing_range"]) == scenario_range
    assert float(limited["effective_aerial_sensing_range"]) == scenario_range
    assert float(full["effective_aerial_sensing_range"]) == 75.0
    assert limited_metadata["aerial_sensing"]["overridden"] is False
    assert full_metadata["aerial_sensing"]["overridden"] is True
    assert full_metadata["aerial_sensing"]["covers_complete_domain"] is True


def test_noisy_measurement_mode_is_opt_in_deterministic_and_recorded(
    tmp_path: Path,
) -> None:
    scenario = tmp_path / "multifidelity" / "raw.npz"
    run_multifidelity_comparison(
        "configs/multifidelity_ablation_smoke.yaml", scenario, episodes=1, num_steps=6
    )
    oracle = run_egerstedt_comparison(scenario, tmp_path / "oracle.npz")
    noisy_a = run_egerstedt_comparison(
        scenario, tmp_path / "noisy_a.npz", measurement_model="noisy"
    )
    noisy_b = run_egerstedt_comparison(
        scenario, tmp_path / "noisy_b.npz", measurement_model="noisy"
    )
    default_metadata, default = load_archive(
        oracle, expected_kind=EGERSTEDT_COMPARISON_RAW_ARCHIVE_KIND
    )
    metadata, first = load_archive(
        noisy_a, expected_kind=EGERSTEDT_COMPARISON_RAW_ARCHIVE_KIND
    )
    _, second = load_archive(noisy_b, expected_kind=EGERSTEDT_COMPARISON_RAW_ARCHIVE_KIND)

    assert default_metadata["algorithm_assumptions"]["known_truth_density"] is True
    assert default_metadata["measurement_model"] == "oracle"
    assert metadata["algorithm_assumptions"]["known_truth_density"] is False
    assert metadata["measurement_model"] == "noisy"
    assert metadata["measurement"]["low_noise_variance"] > 0.0
    assert metadata["measurement"]["high_noise_variance"] > 0.0
    np.testing.assert_array_equal(first["ground_positions"], second["ground_positions"])
    assert not np.allclose(first["ground_positions"], default["ground_positions"])
    assert np.all(np.isfinite(first["ground_positions"]))


def test_unknown_measurement_model_is_rejected(tmp_path: Path) -> None:
    import pytest

    scenario = tmp_path / "raw.npz"
    run_multifidelity_comparison(
        "configs/multifidelity_ablation_smoke.yaml", scenario, episodes=1, num_steps=2
    )
    with pytest.raises(ValueError, match="measurement_model"):
        run_egerstedt_comparison(
            scenario, tmp_path / "out.npz", measurement_model="mystery"
        )
