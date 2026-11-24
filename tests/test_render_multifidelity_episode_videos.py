"""Deterministic contracts for offline selected-episode MP4 rendering."""

from __future__ import annotations

from contextlib import AbstractContextManager
import hashlib
import os
from pathlib import Path
import subprocess
import sys

import numpy as np
import pytest

from evaluation.render_multifidelity_episode_videos import (
    VIDEO_NAMES,
    compute_episode_metrics,
    load_episode_replay,
    parse_args,
    render_episode_videos,
)
from evaluation.run_multifidelity_composition import run_composition_sweep


@pytest.fixture(scope="module")
def replay_archive(tmp_path_factory: pytest.TempPathFactory) -> Path:
    output = tmp_path_factory.mktemp("episode_video") / "raw.npz"
    run_composition_sweep(
        "configs/multifidelity_composition_smoke.yaml",
        output,
        episodes=1,
        num_steps=4,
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
        self.opened = False

    def saving(self, figure, path: Path, dpi: int) -> _FakeSaving:
        assert path == self.path
        assert dpi >= 72
        return _FakeSaving(self, path)

    def grab_frame(self) -> None:
        assert self.opened
        self.frames += 1


def test_cli_selects_composition_episode_and_mp4_settings(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    monkeypatch.setattr(
        sys,
        "argv",
        [
            "render_multifidelity_episode_videos.py",
            "--composition",
            "A1/G1",
            "--episode",
            "3",
            "--fps",
            "12",
            "--frame-interval",
            "4",
        ],
    )
    arguments = parse_args()
    assert arguments.input == Path("output/multifidelity_composition_raw.npz")
    assert arguments.composition == "A1/G1"
    assert arguments.episode == 3
    assert arguments.fps == 12
    assert arguments.frame_interval == 4


def test_cli_supports_direct_execution(tmp_path: Path) -> None:
    environment = os.environ.copy()
    environment["MPLCONFIGDIR"] = str(tmp_path / "mplconfig")
    completed = subprocess.run(
        [
            sys.executable,
            "evaluation/render_multifidelity_episode_videos.py",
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


def test_episode_loader_selects_active_robots_and_asynchronous_posteriors(
    replay_archive: Path,
) -> None:
    replay = load_episode_replay(
        replay_archive,
        composition="A1/G1",
        episode=0,
    )

    assert replay.composition == "A1/G1"
    assert replay.episode == 0
    assert replay.seed == 104
    assert replay.aerial_states.shape == (5, 1, 6)
    assert replay.ground_states.shape == (5, 1, 6)
    assert replay.step_times.shape == (4,)
    assert replay.posterior_steps.ndim == 1
    assert replay.posterior_steps.size < replay.step_times.size
    assert np.all(np.diff(replay.posterior_steps) > 0)
    assert replay.posterior_density.shape[1] == replay.query_points.shape[0]


def test_episode_metrics_reuse_repository_equations(replay_archive: Path) -> None:
    replay = load_episode_replay(
        replay_archive,
        composition="A1/G1",
        episode=0,
    )
    metrics = compute_episode_metrics(replay)

    assert set(metrics) == {"nrmse", "kl", "nlpd", "H", "effectiveness"}
    for name in ("nrmse", "kl", "nlpd"):
        assert metrics[name].steps.shape == replay.posterior_steps.shape
        assert np.all(np.isfinite(metrics[name].values))
    for name in ("H", "effectiveness"):
        assert metrics[name].steps.shape == replay.step_times.shape
        assert np.all(np.isfinite(metrics[name].values))
    assert np.all(metrics["H"].values >= 0.0)
    assert np.all((metrics["effectiveness"].values >= 0.0))
    assert np.all((metrics["effectiveness"].values <= 1.0))

    positions = replay.ground_states[1, :, :2]
    squared_distances = np.sum(
        (replay.query_points[:, None, :] - positions[None, :, :]) ** 2,
        axis=2,
    )
    expected_h = np.sum(
        np.min(squared_distances, axis=1)
        * replay.truth_density
        * replay.integration_weights
    )
    assert metrics["H"].values[0] == pytest.approx(expected_h)


def test_renderer_writes_seven_mp4s_without_mutating_raw_archive(
    replay_archive: Path,
    tmp_path: Path,
) -> None:
    writers: list[_FakeWriter] = []

    def factory(path: Path, fps: int) -> _FakeWriter:
        writer = _FakeWriter(path, fps)
        writers.append(writer)
        return writer

    before = _sha256(replay_archive)
    outputs = render_episode_videos(
        replay_archive,
        composition="A1/G1",
        episode=0,
        output_directory=tmp_path / "videos",
        fps=9,
        frame_interval=2,
        dpi=80,
        writer_factory=factory,
    )

    assert tuple(outputs) == VIDEO_NAMES
    assert len(writers) == 7
    assert {path.suffix for path in outputs.values()} == {".mp4"}
    assert all(path.read_bytes() == b"synthetic-mp4" for path in outputs.values())
    assert all(writer.fps == 9 for writer in writers)
    assert {writer.frames for writer in writers} == {3}
    assert _sha256(replay_archive) == before


def test_zero_ground_composition_has_no_h_or_effectiveness(
    replay_archive: Path,
) -> None:
    with pytest.raises(ValueError, match="at least one ground robot"):
        load_episode_replay(
            replay_archive,
            composition="A2/G0",
            episode=0,
        )


def _sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()
