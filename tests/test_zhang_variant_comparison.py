"""Contracts for direct standard-Zhang versus Zhang-LR comparison."""

from __future__ import annotations

from pathlib import Path
import subprocess
import sys

import numpy as np
import yaml

from evaluation.comparison_io import (
    ZHANG_COMPARISON_RAW_ARCHIVE_KIND,
    ZHANG_VARIANT_COMPARISON_EVALUATED_ARCHIVE_KIND,
    load_archive,
)
from evaluation.run_zhang_variant_comparison import run_zhang_variant_comparison


def test_zhang_variant_comparison_cli_supports_direct_execution() -> None:
    completed = subprocess.run(
        [sys.executable, "evaluation/run_zhang_variant_comparison.py", "--help"],
        cwd=Path.cwd(),
        capture_output=True,
        text=True,
        check=False,
    )
    assert completed.returncode == 0, completed.stderr
    assert "--standard-config" in completed.stdout
    assert "--lr-config" in completed.stdout
    assert "--scenario" in completed.stdout


def test_one_command_zhang_variant_comparison_produces_direct_differences(
    tmp_path: Path,
) -> None:
    config = _comparison_smoke_config(tmp_path)
    result = run_zhang_variant_comparison(
        config,
        tmp_path / "comparison",
        standard_config_path="configs/zhang_comparison_smoke.yaml",
        lr_config_path="configs/zhang_lr_comparison_smoke.yaml",
        episodes=1,
        num_steps=8,
        episode=0,
        progress=False,
    )

    assert result.scenario.is_file()
    assert result.standard_raw.is_file()
    assert result.lr_raw.is_file()
    assert result.evaluated.is_file()
    assert result.plot.is_file()
    assert result.plot.stat().st_size > 10_000

    standard_metadata, standard = load_archive(
        result.standard_raw,
        expected_kind=ZHANG_COMPARISON_RAW_ARCHIVE_KIND,
    )
    lr_metadata, limited = load_archive(
        result.lr_raw,
        expected_kind=ZHANG_COMPARISON_RAW_ARCHIVE_KIND,
    )
    assert standard_metadata["method"] == "zhang"
    assert lr_metadata["method"] == "zhang_lr"
    np.testing.assert_array_equal(
        standard["initial_aerial_positions"], limited["initial_aerial_positions"]
    )
    np.testing.assert_array_equal(
        standard["initial_ground_positions"], limited["initial_ground_positions"]
    )

    metadata, values = load_archive(
        result.evaluated,
        expected_kind=ZHANG_VARIANT_COMPARISON_EVALUATED_ARCHIVE_KIND,
    )
    assert metadata["methods"] == ["zhang", "zhang_lr"]
    assert metadata["paired_scenario"] is True
    assert values["coverage"].shape == (2, 1, 9)
    assert values["aerial_position_difference"].shape == (1, 9, 2)
    assert values["ground_position_difference"].shape == (1, 9, 3)
    assert values["cell_support_fraction"].shape == (2, 1, 9, 2)
    assert np.max(values["aerial_position_difference"]) > 0.0
    assert np.all(values["ground_position_difference"] >= 0.0)
    np.testing.assert_allclose(values["cell_support_fraction"][0], 1.0)
    assert np.any(values["cell_support_fraction"][1] < 1.0)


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
