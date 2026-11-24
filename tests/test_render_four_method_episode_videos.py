"""Contracts for offline four-method selected-episode MP4 rendering."""

from __future__ import annotations

from contextlib import AbstractContextManager
import os
from pathlib import Path
import subprocess
import sys

import numpy as np
import pytest
import yaml

from evaluation.render_four_method_episode_videos import (
    AERIAL_COLOR,
    DENSITY_COLORMAP,
    DENSITY_DIFFERENCE_COLORMAP,
    GROUND_COLOR,
    IMAGE_NAMES,
    VARIANCE_COLORMAP,
    VIDEO_NAMES,
    comparison_density_fields,
    comparison_spatial_fields,
    compute_reconstruction_metrics,
    load_four_method_replay,
    mfgp_frame_fields,
    parse_args,
    render_four_method_episode_images,
    render_four_method_episode_videos,
    static_image_fields,
)
from evaluation.run_four_method_comparison_pipeline import (
    run_four_method_comparison_pipeline,
)


@pytest.fixture(scope="module")
def four_method_directory(tmp_path_factory: pytest.TempPathFactory) -> Path:
    root = tmp_path_factory.mktemp("four_method_video")
    with Path("configs/multifidelity_ablation_smoke.yaml").open(
        encoding="utf-8"
    ) as stream:
        document = yaml.safe_load(stream)
    document["aerial"]["simulation"]["num_agents"] = 2
    document["ground"]["simulation"]["num_agents"] = 3
    document["ground"]["simulation"]["num_obstacles"] = 0
    config = root / "comparison.yaml"
    config.write_text(yaml.safe_dump(document, sort_keys=False), encoding="utf-8")
    output = root / "comparison"
    run_four_method_comparison_pipeline(
        config,
        "configs/zhang_comparison_smoke.yaml",
        output,
        episodes=1,
        num_steps=4,
        egerstedt_full_range=75.0,
        bootstrap_samples=10,
        progress=False,
    )
    return output


class _Saving(AbstractContextManager[None]):
    def __init__(self, writer: "_Writer", path: Path) -> None:
        self.writer = writer
        self.path = path

    def __enter__(self) -> None:
        self.writer.opened = True
        return None

    def __exit__(self, *args) -> None:
        self.path.write_bytes(b"four-method-mp4")
        return None


class _Writer:
    def __init__(self, path: Path, fps: int) -> None:
        self.path = path
        self.fps = fps
        self.frames = 0
        self.opened = False
        self.figure = None

    def saving(self, figure, path: Path, dpi: int) -> _Saving:
        assert path == self.path
        assert dpi >= 72
        self.figure = figure
        return _Saving(self, path)

    def grab_frame(self) -> None:
        assert self.opened
        self.frames += 1


def test_cli_defaults_to_four_method_comparison(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    monkeypatch.setattr(
        sys,
        "argv",
        [
            "render_four_method_episode_videos.py",
            "--episode",
            "3",
            "--fps",
            "12",
            "--frame-interval",
            "4",
        ],
    )
    arguments = parse_args()
    assert arguments.input_dir == Path("output/four_method_comparison")
    assert arguments.episode == 3
    assert arguments.fps == 12
    assert arguments.frame_interval == 4
    assert AERIAL_COLOR == "tab:orange"
    assert GROUND_COLOR == "tab:green"


def test_cli_supports_direct_execution(tmp_path: Path) -> None:
    environment = os.environ.copy()
    environment["MPLCONFIGDIR"] = str(tmp_path / "mplconfig")
    completed = subprocess.run(
        [sys.executable, "evaluation/render_four_method_episode_videos.py", "--help"],
        cwd=Path.cwd(),
        env=environment,
        capture_output=True,
        text=True,
        check=False,
    )
    assert completed.returncode == 0, completed.stderr
    assert "--input-dir" in completed.stdout
    assert "--episode" in completed.stdout
    assert ".mp4" in completed.stdout


def test_loader_selects_four_paired_methods_and_mfgp_posteriors(
    four_method_directory: Path,
) -> None:
    replay = load_four_method_replay(four_method_directory, episode=0)

    assert replay.method_names == (
        "multifidelity_lr",
        "egerstedt_lr",
        "egerstedt_full",
        "zhang_full",
    )
    assert replay.seed == 91
    assert replay.step_times.shape == (4,)
    assert len(replay.aerial_positions) == len(replay.ground_positions) == 4
    assert all(values.shape[0] == 5 for values in replay.aerial_positions)
    assert all(values.shape[0] == 5 for values in replay.ground_positions)
    assert replay.posterior_steps[0] == 0
    assert replay.posterior_density.shape[1] == replay.query_points.shape[0]


def test_metric_histories_use_mfgp_reconstruction_and_saved_four_method_values(
    four_method_directory: Path,
) -> None:
    replay = load_four_method_replay(four_method_directory, episode=0)
    reconstruction = compute_reconstruction_metrics(replay)

    assert set(reconstruction) == {"nrmse", "kl", "nlpd"}
    assert all(
        series.values.shape == replay.posterior_steps.shape
        for series in reconstruction.values()
    )
    np.testing.assert_array_equal(
        replay.comparison_metrics["L"], replay.locational_cost
    )
    np.testing.assert_array_equal(
        replay.comparison_metrics["effectiveness"], replay.effectiveness
    )
    assert replay.locational_cost.shape == (4, 5)
    assert replay.effectiveness.shape == (4, 5)


def test_proposed_comparison_panel_uses_latest_mfgp_estimate(
    four_method_directory: Path,
) -> None:
    replay = load_four_method_replay(four_method_directory, episode=0)
    step = int(replay.posterior_steps[-1])
    fields = comparison_density_fields(replay, step)

    np.testing.assert_array_equal(fields[0], replay.posterior_density[-1])
    for field in fields[1:]:
        np.testing.assert_array_equal(field, replay.truth_density)


def test_static_images_use_truth_and_final_mfgp_posterior(
    four_method_directory: Path,
) -> None:
    replay = load_four_method_replay(four_method_directory, episode=0)
    fields = static_image_fields(replay)

    assert tuple(fields) == IMAGE_NAMES
    np.testing.assert_array_equal(fields["ground_truth_density"], replay.truth_density)
    np.testing.assert_array_equal(
        fields["estimated_density_trajectories"], replay.posterior_density[-1]
    )
    np.testing.assert_array_equal(
        fields["variance_trajectories"], replay.posterior_variance[-1]
    )
    np.testing.assert_allclose(
        fields["density_difference_trajectories"],
        replay.posterior_density[-1] - replay.truth_density,
    )
    assert DENSITY_COLORMAP == "Reds"
    assert VARIANCE_COLORMAP == "Greys"
    assert DENSITY_DIFFERENCE_COLORMAP == "RdBu_r"


def test_live_spatial_fields_use_latest_causal_mfgp_posterior(
    four_method_directory: Path,
) -> None:
    replay = load_four_method_replay(four_method_directory, episode=0)
    step = int(replay.posterior_steps[-1])
    fields = mfgp_frame_fields(replay, step)

    np.testing.assert_array_equal(fields["density"], replay.posterior_density[-1])
    np.testing.assert_array_equal(fields["variance"], replay.posterior_variance[-1])
    np.testing.assert_allclose(
        fields["density_difference"],
        replay.posterior_density[-1] - replay.truth_density,
    )
    panels = comparison_spatial_fields(replay, step)
    np.testing.assert_array_equal(panels[0], replay.truth_density)
    np.testing.assert_array_equal(panels[1], replay.posterior_density[-1])
    np.testing.assert_array_equal(panels[2], replay.posterior_variance[-1])
    np.testing.assert_allclose(
        panels[3], replay.posterior_density[-1] - replay.truth_density
    )


def test_static_image_renderer_writes_four_png_files(
    four_method_directory: Path,
    tmp_path: Path,
) -> None:
    outputs = render_four_method_episode_images(
        four_method_directory,
        episode=0,
        output_directory=tmp_path / "images",
        dpi=80,
    )

    assert tuple(outputs) == IMAGE_NAMES
    assert {path.suffix for path in outputs.values()} == {".png"}
    assert all(
        path.is_file() and path.stat().st_size > 1_000 for path in outputs.values()
    )


def test_renderer_writes_ten_mp4s_with_synchronized_frame_counts(
    four_method_directory: Path,
    tmp_path: Path,
) -> None:
    writers: list[_Writer] = []

    def factory(path: Path, fps: int) -> _Writer:
        writer = _Writer(path, fps)
        writers.append(writer)
        return writer

    outputs = render_four_method_episode_videos(
        four_method_directory,
        episode=0,
        output_directory=tmp_path / "videos",
        fps=9,
        frame_interval=2,
        dpi=80,
        writer_factory=factory,
    )

    assert tuple(outputs) == VIDEO_NAMES
    assert VIDEO_NAMES[-2:] == ("L", "effectiveness")
    assert len(writers) == 10
    assert {path.suffix for path in outputs.values()} == {".mp4"}
    assert all(path.read_bytes() == b"four-method-mp4" for path in outputs.values())
    assert all(writer.fps == 9 for writer in writers)
    assert {writer.frames for writer in writers} == {3}
    assert outputs["L"].name == "four_method_L.mp4"
    assert outputs["density_comparison"].name == "four_method_density_comparison.mp4"
    assert outputs["variance"].name == "mfgp_variance.mp4"
    assert outputs["density_difference"].name == "mfgp_density_difference.mp4"
    assert outputs["spatial_comparison"].name == (
        "mfgp_spatial_reconstruction_comparison.mp4"
    )
    assert {
        "ground_truth_density.png",
        "mfgp_trajectories_estimated_density.png",
        "mfgp_trajectories_variance.png",
        "mfgp_trajectories_density_difference.png",
    } <= {path.name for path in (tmp_path / "videos").iterdir()}

    all_titles = [axis.get_title() for writer in writers for axis in writer.figure.axes]
    assert not any(
        fragment in title
        for title in all_titles
        for fragment in ("episode=", "step=", "higher is better", "lower is better")
    )
    spatial_titles = [axis.get_title() for axis in writers[3].figure.axes[:4]]
    assert spatial_titles == [
        "Ground truth",
        "MFGP estimate",
        "MFGP variance",
        "MFGP density difference (estimate − truth)",
    ]
    locational_axis = writers[8].figure.axes[0]
    effectiveness_axis = writers[9].figure.axes[0]
    assert locational_axis.get_title() == r"Locational cost $\mathcal{L}$"
    assert effectiveness_axis.get_title() == (
        r"Footprint-normalized effectiveness $\mathcal{E}$"
    )
    assert locational_axis.get_ylabel() == ""
    assert effectiveness_axis.get_ylabel() == ""


def test_invalid_episode_is_rejected(four_method_directory: Path) -> None:
    with pytest.raises(IndexError, match="episode"):
        load_four_method_replay(four_method_directory, episode=1)
