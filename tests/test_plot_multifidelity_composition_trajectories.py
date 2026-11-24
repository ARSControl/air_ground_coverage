"""Tests for plotting saved team-composition episode trajectories."""

from __future__ import annotations

import hashlib
import os
from pathlib import Path
import subprocess
import sys

import matplotlib.pyplot as plt
import numpy as np
import pytest

from evaluation.multifidelity_composition_io import RAW_ARCHIVE_KIND, load_archive
from evaluation.plot_multifidelity_composition_trajectories import (
    parse_args,
    plot_composition_trajectories,
    select_final_posterior_record,
)
from evaluation.run_multifidelity_composition import run_composition_sweep


@pytest.fixture(scope="module")
def smoke_raw_archive(tmp_path_factory: pytest.TempPathFactory) -> Path:
    output = tmp_path_factory.mktemp("composition_trajectories") / "raw.npz"
    run_composition_sweep(
        "configs/multifidelity_composition_smoke.yaml",
        output,
        episodes=1,
        num_steps=4,
    )
    return output


def test_cli_requires_explicit_composition_and_defaults_to_first_episode(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    monkeypatch.setattr(
        sys,
        "argv",
        [
            "plot_multifidelity_composition_trajectories.py",
            "--composition",
            "A1/G1",
        ],
    )
    arguments = parse_args()
    assert arguments.input == Path("output/multifidelity_composition_raw.npz")
    assert arguments.composition == "A1/G1"
    assert arguments.episode == 0
    assert arguments.output is None


def test_cli_supports_direct_execution(tmp_path: Path) -> None:
    environment = os.environ.copy()
    environment["MPLCONFIGDIR"] = str(tmp_path / "mplconfig")
    completed = subprocess.run(
        [
            sys.executable,
            "evaluation/plot_multifidelity_composition_trajectories.py",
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


@pytest.mark.parametrize("composition", ("A2/G0", "A1/G1", "A0/G2"))
def test_plotter_supports_homogeneous_and_mixed_saved_episodes(
    smoke_raw_archive: Path,
    tmp_path: Path,
    composition: str,
) -> None:
    output = tmp_path / f"{composition.replace('/', '_')}.png"
    archive_hash = _sha256(smoke_raw_archive)
    returned = plot_composition_trajectories(
        smoke_raw_archive,
        composition=composition,
        episode=0,
        output_path=output,
    )

    assert returned == output
    assert output.read_bytes().startswith(b"\x89PNG\r\n\x1a\n")
    image = plt.imread(output)
    assert image.shape[0] > 700
    assert image.shape[1] > 1200
    assert _sha256(smoke_raw_archive) == archive_hash


def test_final_reconstruction_is_the_latest_saved_episode_posterior(
    smoke_raw_archive: Path,
) -> None:
    _, values = load_archive(smoke_raw_archive, expected_kind=RAW_ARCHIVE_KIND)
    composition = list(values["composition_names"]).index("A1/G1")
    selected = np.flatnonzero(
        (values["posterior_composition"] == composition)
        & (values["posterior_episode"] == 0)
    )
    expected = selected[
        np.lexsort(
            (
                values["posterior_version"][selected],
                values["posterior_time"][selected],
                values["posterior_step"][selected],
            )
        )[-1]
    ]

    record = select_final_posterior_record(values, composition, 0)

    assert record.step == int(values["posterior_step"][expected])
    assert record.version == int(values["posterior_version"][expected])
    assert record.time == float(values["posterior_time"][expected])
    np.testing.assert_array_equal(record.high_mean, values["posterior_mean"][expected])
    assert not record.high_mean.flags.writeable


def test_invalid_composition_and_episode_are_rejected(
    smoke_raw_archive: Path, tmp_path: Path
) -> None:
    with pytest.raises(ValueError, match="unknown composition"):
        plot_composition_trajectories(
            smoke_raw_archive,
            composition="A3/G5",
            episode=0,
            output_path=tmp_path / "unknown.png",
        )
    with pytest.raises(IndexError, match="episode"):
        plot_composition_trajectories(
            smoke_raw_archive,
            composition="A1/G1",
            episode=1,
            output_path=tmp_path / "episode.png",
        )


def _sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()
