"""Tests for the deterministic line-of-sight sampling milestone figure."""

from pathlib import Path

from examples.plot_line_of_sight_sampling_milestone import (
    render_line_of_sight_sampling,
)


def test_line_of_sight_sampling_figure_is_written(tmp_path: Path) -> None:
    output = tmp_path / "line_of_sight.png"

    assert render_line_of_sight_sampling(output) == output
    assert output.is_file()
    assert output.stat().st_size > 0
