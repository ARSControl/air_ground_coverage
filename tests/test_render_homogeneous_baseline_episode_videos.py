"""Contracts for homogeneous-baseline selected-episode MP4 rendering."""

from __future__ import annotations

from contextlib import AbstractContextManager
import hashlib
import os
from pathlib import Path
import subprocess
import sys

from matplotlib.figure import Figure
import numpy as np
import pytest

from evaluation.render_homogeneous_baseline_episode_videos import (
    VIDEO_NAMES,
    comparison_density_fields,
    comparison_reconstruction_metrics,
    load_homogeneous_baseline_replay,
    parse_args,
    render_homogeneous_baseline_episode_videos,
)
from evaluation.run_multifidelity_composition import run_composition_sweep


@pytest.fixture(scope="module")
def homogeneous_archive(tmp_path_factory: pytest.TempPathFactory) -> Path:
    output = tmp_path_factory.mktemp("homogeneous_video") / "raw.npz"
    run_composition_sweep(
        "configs/multifidelity_composition_smoke.yaml",
        output,
        episodes=1,
        num_steps=6,
    )
    return output


class _FakeSaving(AbstractContextManager[None]):
    def __init__(self, writer: "_FakeWriter", path: Path) -> None:
        self.writer = writer
        self.path = path

    def __enter__(self) -> None:
        self.writer.opened = True
        return None

    def __exit__(self, *args) -> None:
        self.path.write_bytes(b"synthetic-mp4")
        return None


class _FakeWriter:
    def __init__(self, path: Path, fps: int) -> None:
        self.path = path
        self.fps = fps
        self.frames = 0
        self.figure: Figure | None = None
        self.opened = False

    def saving(self, figure: Figure, path: Path, dpi: int) -> _FakeSaving:
        assert path == self.path
        assert dpi >= 72
        self.figure = figure
        return _FakeSaving(self, path)

    def grab_frame(self) -> None:
        assert self.opened
        self.frames += 1


def test_cli_selects_heterogeneous_composition_episode_and_mp4_settings(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    monkeypatch.setattr(
        sys,
        "argv",
        [
            "render_homogeneous_baseline_episode_videos.py",
            "--composition",
            "A2/G8",
            "--episode",
            "7",
            "--fps",
            "12",
            "--frame-interval",
            "4",
        ],
    )
    arguments = parse_args()
    assert arguments.input == Path("output/multifidelity_composition_raw.npz")
    assert arguments.composition == "A2/G8"
    assert arguments.episode == 7
    assert arguments.fps == 12
    assert arguments.frame_interval == 4


def test_cli_supports_direct_execution(tmp_path: Path) -> None:
    environment = os.environ.copy()
    environment["MPLCONFIGDIR"] = str(tmp_path / "mplconfig")
    completed = subprocess.run(
        [
            sys.executable,
            "evaluation/render_homogeneous_baseline_episode_videos.py",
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
    assert ".mp4" in completed.stdout


def test_loader_pairs_heterogeneous_and_homogeneous_endpoints(
    homogeneous_archive: Path,
) -> None:
    comparison = load_homogeneous_baseline_replay(
        homogeneous_archive,
        composition="A1/G1",
        episode=0,
    )

    assert comparison.labels == (
        "Proposed A1/G1",
        "Aerial-only A2/G0",
        "Ground-only A0/G2",
    )
    assert tuple(replay.composition for replay in comparison.replays) == (
        "A1/G1",
        "A2/G0",
        "A0/G2",
    )
    proposed, aerial_only, ground_only = comparison.replays
    assert aerial_only.ground_states.shape[1] == 0
    assert ground_only.aerial_states.shape[1] == 0
    for baseline in (aerial_only, ground_only):
        np.testing.assert_array_equal(baseline.step_times, proposed.step_times)
        np.testing.assert_array_equal(baseline.truth_field, proposed.truth_field)
        np.testing.assert_array_equal(baseline.truth_density, proposed.truth_density)


def test_comparison_reconstruction_metrics_use_each_saved_posterior(
    homogeneous_archive: Path,
) -> None:
    comparison = load_homogeneous_baseline_replay(
        homogeneous_archive,
        composition="A1/G1",
        episode=0,
    )
    metrics = comparison_reconstruction_metrics(comparison)

    assert set(metrics) == {"nrmse", "kl", "nlpd"}
    for series_by_method in metrics.values():
        assert len(series_by_method) == 3
        for replay, series in zip(comparison.replays, series_by_method, strict=True):
            np.testing.assert_array_equal(series.steps, replay.posterior_steps)
            assert np.all(np.isfinite(series.values))


def test_density_fields_use_latest_estimate_or_shared_truth(
    homogeneous_archive: Path,
) -> None:
    comparison = load_homogeneous_baseline_replay(
        homogeneous_archive,
        composition="A1/G1",
        episode=0,
    )
    estimated = comparison_density_fields(comparison, step=5, estimated=True)
    truth = comparison_density_fields(comparison, step=5, estimated=False)

    for replay, field in zip(comparison.replays, estimated, strict=True):
        np.testing.assert_array_equal(field, replay.posterior_density[-1])
    for field in truth:
        np.testing.assert_array_equal(field, comparison.replays[0].truth_density)


def test_renderer_writes_five_static_titled_mp4s_without_mutating_archive(
    homogeneous_archive: Path,
    tmp_path: Path,
) -> None:
    writers: list[_FakeWriter] = []

    def factory(path: Path, fps: int) -> _FakeWriter:
        writer = _FakeWriter(path, fps)
        writers.append(writer)
        return writer

    before = _sha256(homogeneous_archive)
    outputs = render_homogeneous_baseline_episode_videos(
        homogeneous_archive,
        composition="A1/G1",
        episode=0,
        output_directory=tmp_path / "videos",
        fps=9,
        frame_interval=2,
        dpi=80,
        writer_factory=factory,
    )

    assert tuple(outputs) == VIDEO_NAMES
    assert len(writers) == 5
    assert {path.suffix for path in outputs.values()} == {".mp4"}
    assert all(path.read_bytes() == b"synthetic-mp4" for path in outputs.values())
    assert all(writer.fps == 9 for writer in writers)
    assert {writer.frames for writer in writers} == {4}
    assert _sha256(homogeneous_archive) == before

    figures = [writer.figure for writer in writers]
    assert all(figure is not None for figure in figures)
    titles = [
        axis.get_title().lower()
        for figure in figures
        if figure is not None
        for axis in figure.axes
    ]
    assert not any(
        fragment in title
        for title in titles
        for fragment in ("episode", "step=", "higher is better", "lower is better")
    )
    for metric_writer in writers[2:]:
        assert metric_writer.figure is not None
        metric_axis = metric_writer.figure.axes[0]
        assert len(metric_axis.get_legend().get_texts()) == 3


def test_loader_rejects_a_homogeneous_proposed_selection(
    homogeneous_archive: Path,
) -> None:
    with pytest.raises(ValueError, match="heterogeneous"):
        load_homogeneous_baseline_replay(
            homogeneous_archive,
            composition="A2/G0",
            episode=0,
        )


def _sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()
