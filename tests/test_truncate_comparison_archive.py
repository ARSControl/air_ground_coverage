import numpy as np
import pytest

from evaluation.comparison_io import (
    EGERSTEDT_COMPARISON_RAW_ARCHIVE_KIND,
    load_archive,
    save_archive,
    scenario_fingerprint,
)
from evaluation.truncate_comparison_archive import truncate_comparison_archive


def _scenario(states: int, episodes: int = 2) -> dict[str, np.ndarray]:
    return dict(
        seeds=np.arange(episodes),
        state_times=np.linspace(0.0, 0.1 * (states - 1), states),
        query_points=np.zeros((4, 2)),
        integration_weights=np.ones(4),
        truth_field_grid=np.ones((episodes, 2, 2)),
        truth_density=np.ones((episodes, 4)) / 4,
        free_mask=np.ones((episodes, 4), dtype=bool),
        map_grid=np.zeros((episodes, 2, 2), dtype=np.int8),
        initial_aerial_states=np.zeros((episodes, 1, 6)),
        initial_ground_states=np.zeros((episodes, 1, 6)),
        aerial_sensing_range=np.asarray(10.0),
        ground_sensing_range=np.asarray(5.0),
    )


def test_truncation_keeps_prefix_and_rehashes_scenario(tmp_path) -> None:
    arrays = _scenario(11)
    arrays["ground_positions"] = np.arange(2 * 11 * 1 * 2, dtype=float).reshape(
        2, 11, 1, 2
    )
    arrays["step_timings"] = np.ones((2, 10, 3))
    arrays["phase_transition_time"] = np.asarray([0.3, 0.9])
    source = save_archive(
        tmp_path / "raw.npz",
        kind=EGERSTEDT_COMPARISON_RAW_ARCHIVE_KIND,
        metadata=dict(num_steps=10, scenario_fingerprint=scenario_fingerprint(arrays)),
        arrays=arrays,
    )
    destination = truncate_comparison_archive(
        source,
        tmp_path / "short.npz",
        duration=0.5,
        expected_kind=EGERSTEDT_COMPARISON_RAW_ARCHIVE_KIND,
    )
    metadata, short = load_archive(
        destination, expected_kind=EGERSTEDT_COMPARISON_RAW_ARCHIVE_KIND
    )
    assert short["state_times"].shape == (6,)
    np.testing.assert_array_equal(
        short["ground_positions"], arrays["ground_positions"][:, :6]
    )
    assert short["step_timings"].shape == (2, 5, 3)
    np.testing.assert_array_equal(
        short["phase_transition_time"], arrays["phase_transition_time"]
    )
    assert metadata["num_steps"] == 5
    assert metadata["scenario_fingerprint"] == scenario_fingerprint(short)
    assert metadata["truncated_from"]["num_steps"] == 10
    assert metadata["truncated_from"]["source"] == str(source)


def test_truncation_rejects_longer_or_off_grid_duration(tmp_path) -> None:
    arrays = _scenario(11)
    source = save_archive(
        tmp_path / "raw.npz",
        kind=EGERSTEDT_COMPARISON_RAW_ARCHIVE_KIND,
        metadata=dict(num_steps=10),
        arrays=arrays,
    )
    with pytest.raises(ValueError, match="exceeds"):
        truncate_comparison_archive(
            source,
            tmp_path / "a.npz",
            duration=2.0,
            expected_kind=EGERSTEDT_COMPARISON_RAW_ARCHIVE_KIND,
        )
    with pytest.raises(ValueError, match="state time"):
        truncate_comparison_archive(
            source,
            tmp_path / "b.npz",
            duration=0.55,
            expected_kind=EGERSTEDT_COMPARISON_RAW_ARCHIVE_KIND,
        )
