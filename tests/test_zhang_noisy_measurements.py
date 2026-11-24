"""Opt-in noisy-measurement mode of the Zhang baseline runner."""

from __future__ import annotations

from pathlib import Path

import numpy as np
import pytest

from evaluation.comparison_io import load_archive
from evaluation.run_multifidelity_comparison import run_multifidelity_comparison
from evaluation.run_zhang_comparison import run_zhang_comparison
from tests.test_three_method_comparison_pipeline import _comparison_smoke_config

SMOKE_ZHANG = "configs/zhang_comparison_smoke.yaml"


def _scenario(tmp_path: Path) -> Path:
    scenario = tmp_path / "multifidelity" / "raw.npz"
    run_multifidelity_comparison(
        _comparison_smoke_config(tmp_path), scenario, episodes=1, num_steps=6
    )
    return scenario


def _kind(path: Path) -> str:
    import json

    with np.load(path, allow_pickle=False) as archive:
        return json.loads(str(archive["metadata_json"]))["archive_kind"]


def test_noisy_mode_is_opt_in_deterministic_and_recorded(tmp_path: Path) -> None:
    scenario = _scenario(tmp_path)
    oracle = run_zhang_comparison(scenario, tmp_path / "oracle.npz", config_path=SMOKE_ZHANG)
    first = run_zhang_comparison(
        scenario, tmp_path / "noisy_a.npz", config_path=SMOKE_ZHANG,
        measurement_model="noisy"
    )
    second = run_zhang_comparison(
        scenario, tmp_path / "noisy_b.npz", config_path=SMOKE_ZHANG,
        measurement_model="noisy"
    )
    kind = _kind(oracle)
    default_metadata, default = load_archive(oracle, expected_kind=kind)
    metadata, a = load_archive(first, expected_kind=kind)
    _, b = load_archive(second, expected_kind=kind)

    assert default_metadata["measurement_model"] == "oracle"
    assert metadata["measurement_model"] == "noisy"
    assert metadata["algorithm_assumptions"]["known_truth_fields"] is False
    assert default_metadata["algorithm_assumptions"]["known_truth_fields"] is True
    assert metadata["measurement"]["low_noise_variance"] > 0.0
    np.testing.assert_array_equal(a["ground_positions"], b["ground_positions"])
    np.testing.assert_array_equal(a["aerial_positions"], b["aerial_positions"])
    assert np.all(np.isfinite(a["aerial_positions"]))
    assert np.all(np.isfinite(a["ground_positions"]))
    assert default["ground_positions"].shape == a["ground_positions"].shape


def test_unknown_measurement_model_is_rejected(tmp_path: Path) -> None:
    scenario = _scenario(tmp_path)
    with pytest.raises(ValueError, match="measurement_model"):
        run_zhang_comparison(
            scenario, tmp_path / "x.npz", config_path=SMOKE_ZHANG, measurement_model="bad"
        )
