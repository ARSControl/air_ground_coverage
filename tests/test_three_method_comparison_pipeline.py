"""Contracts for the paired multifidelity/Egerstedt/Zhang workflow."""

from __future__ import annotations

from pathlib import Path
import subprocess
import sys

import numpy as np
import yaml

from evaluation.comparison_io import (
    MULTIFIDELITY_COMPARISON_RAW_ARCHIVE_KIND,
    THREE_METHOD_COMPARISON_EVALUATED_ARCHIVE_KIND,
    ZHANG_COMPARISON_RAW_ARCHIVE_KIND,
    load_archive,
    scenario_fingerprint,
)
from evaluation.run_baseline_comparison_pipeline import (
    run_baseline_comparison_pipeline,
)
from evaluation.run_multifidelity_comparison import run_multifidelity_comparison
from evaluation.run_zhang_comparison import run_zhang_comparison
from evaluation.zhang import (
    ZhangParameters,
    ZhangSimulation,
    paper_scalar_fields,
    uniform_grid,
)


def test_publication_comparison_config_is_obstacle_free_a3_g7() -> None:
    with Path("configs/baseline_comparison_a3_g7.yaml").open(
        encoding="utf-8"
    ) as stream:
        document = yaml.safe_load(stream)
    assert document["aerial"]["simulation"]["num_agents"] == 3
    assert document["ground"]["simulation"]["num_agents"] == 7
    assert document["ground"]["simulation"]["num_obstacles"] == 0
    assert document["simulation"]["num_steps"] == 300
    assert document["simulation"]["num_steps"] * document["simulation"]["dt"] == 30
    assert document["aerial"]["ergodic_control"]["mode"] == "decentralized"
    assert document["ground"]["sensor"]["fov_degrees"] == 360.0


def test_three_method_pipeline_cli_supports_direct_execution() -> None:
    completed = subprocess.run(
        [sys.executable, "evaluation/run_baseline_comparison_pipeline.py", "--help"],
        cwd=Path.cwd(),
        capture_output=True,
        text=True,
        check=False,
    )
    assert completed.returncode == 0, completed.stderr
    assert "--zhang-config" in completed.stdout
    assert "--reuse-raw" in completed.stdout


def test_clocked_zhang_mission_holds_ground_until_aerial_deployment_finishes() -> None:
    points, weights, shape = uniform_grid((-1.5, 1.5, -1.5, 1.5), (31, 31))
    low, high = paper_scalar_fields(points)
    ground_initial = np.asarray(
        ((-1.2, -1.0), (-0.6, -1.1), (0.0, -1.0), (0.6, -1.1), (1.2, -1.0))
    )
    simulation = ZhangSimulation(
        points=points,
        integration_weights=weights,
        grid_shape=shape,
        low_field=low,
        high_field=high,
        aerial_positions=np.asarray(((-1.25, -1.2), (-1.0, -1.1))),
        ground_positions=ground_initial,
        parameters=ZhangParameters(
            dt=0.1,
            deployment_gain=1.0,
            deployment_tolerance=0.08,
            deployment_max_steps=200,
            consensus_gain=0.02,
            consensus_iterations=20,
            ground_sensing_range=0.45,
        ),
        rng=np.random.default_rng(4),
        deployment_within_mission=True,
    )

    waited = 0
    while simulation.phase == "deployment" and waited < 200:
        before = simulation.ground_positions.copy()
        result = simulation.step()
        if result.phase == "deployment":
            np.testing.assert_array_equal(simulation.ground_positions, before)
        waited += 1

    assert simulation.phase == "coverage"
    assert simulation.phase_transition_time is not None
    assert simulation.phase_transition_time > 0.0
    transition_time = simulation.phase_transition_time
    before = simulation.ground_positions.copy()
    simulation.step()
    assert simulation.time == transition_time + 0.1
    assert np.any(simulation.ground_positions != before)


def test_paired_zhang_runner_reuses_scenario_and_full_mission_clock(
    tmp_path: Path,
) -> None:
    config = _comparison_smoke_config(tmp_path)
    proposed_path = tmp_path / "multifidelity" / "raw.npz"
    zhang_path = tmp_path / "zhang" / "raw.npz"
    run_multifidelity_comparison(config, proposed_path, episodes=1, num_steps=6)

    returned = run_zhang_comparison(
        proposed_path,
        zhang_path,
        config_path="configs/zhang_comparison_smoke.yaml",
    )

    assert returned == zhang_path
    proposed_metadata, proposed = load_archive(
        proposed_path, expected_kind=MULTIFIDELITY_COMPARISON_RAW_ARCHIVE_KIND
    )
    metadata, zhang = load_archive(
        zhang_path, expected_kind=ZHANG_COMPARISON_RAW_ARCHIVE_KIND
    )
    assert metadata["scenario_fingerprint"] == proposed_metadata["scenario_fingerprint"]
    assert scenario_fingerprint(zhang) == scenario_fingerprint(proposed)
    np.testing.assert_array_equal(zhang["state_times"], proposed["state_times"])
    np.testing.assert_array_equal(
        zhang["ground_positions"][:, 0], proposed["initial_ground_states"][:, :, :2]
    )
    assert zhang["ground_positions"].shape[:2] == (1, 7)
    assert zhang["mission_phase"].shape == (1, 7)
    assert np.isclose(float(zhang["state_times"][-1]), 0.6)
    assert np.all(
        zhang["ground_positions"][0, zhang["mission_phase"][0] == 0]
        == zhang["ground_positions"][0, 0]
    )


def test_paired_zhang_lr_uses_saved_aerial_range_and_records_support(
    tmp_path: Path,
) -> None:
    config = _comparison_smoke_config(tmp_path)
    proposed_path = tmp_path / "multifidelity" / "raw.npz"
    zhang_path = tmp_path / "zhang_lr" / "raw.npz"
    run_multifidelity_comparison(config, proposed_path, episodes=1, num_steps=6)

    run_zhang_comparison(
        proposed_path,
        zhang_path,
        config_path="configs/zhang_lr_comparison_smoke.yaml",
    )

    metadata, zhang = load_archive(
        zhang_path, expected_kind=ZHANG_COMPARISON_RAW_ARCHIVE_KIND
    )
    assert metadata["aerial_sensing"]["mode"] == "limited"
    assert metadata["aerial_sensing"]["paper_faithful"] is False
    assert np.isclose(
        metadata["aerial_sensing"]["physical_range"],
        float(zhang["aerial_sensing_range"]),
    )
    assert zhang["aerial_cell_support_fraction"].shape == (1, 7, 2)
    assert np.all(zhang["aerial_cell_support_fraction"] > 0.0)
    assert np.any(zhang["aerial_cell_support_fraction"] < 1.0)
    assert np.isclose(float(zhang["ground_sensing_range"]), 2.0)


def test_one_command_pipeline_produces_separate_raw_evaluation_and_plots(
    tmp_path: Path,
) -> None:
    config = _comparison_smoke_config(tmp_path)
    result = run_baseline_comparison_pipeline(
        config,
        "configs/zhang_comparison_smoke.yaml",
        tmp_path / "comparison",
        episodes=1,
        num_steps=6,
        bootstrap_samples=20,
        episode=0,
        progress=False,
    )

    assert result.multifidelity_raw.is_file()
    assert result.egerstedt_raw.is_file()
    assert result.zhang_raw.is_file()
    assert result.evaluated.is_file()
    assert result.metrics_plot.is_file()
    assert result.trajectory_plot.is_file()
    metadata, values = load_archive(
        result.evaluated,
        expected_kind=THREE_METHOD_COMPARISON_EVALUATED_ARCHIVE_KIND,
    )
    assert metadata["methods"] == ["multifidelity", "egerstedt", "zhang"]
    assert values["coverage"].shape == (3, 1, 7)
    assert values["locational_cost"].shape == (3, 1, 7)
    assert values["ground_travel_distance"].shape == (3, 1, 7)
    assert values["runtime_total"].shape == (3, 1, 6)
    assert values["final_coverage_ci"].shape == (3, 2)


def test_one_command_pipeline_propagates_zhang_lr_variant(tmp_path: Path) -> None:
    config = _comparison_smoke_config(tmp_path)
    result = run_baseline_comparison_pipeline(
        config,
        "configs/zhang_lr_comparison_smoke.yaml",
        tmp_path / "comparison_lr",
        episodes=1,
        num_steps=6,
        bootstrap_samples=10,
        episode=0,
        progress=False,
    )

    metadata, values = load_archive(
        result.evaluated,
        expected_kind=THREE_METHOD_COMPARISON_EVALUATED_ARCHIVE_KIND,
    )
    assert metadata["zhang_variant"]["mode"] == "limited"
    assert metadata["zhang_variant"]["paper_faithful"] is False
    assert values["zhang_aerial_cell_support_fraction"].shape == (1, 7, 2)
    assert np.any(values["zhang_aerial_cell_support_fraction"] < 1.0)
    assert result.metrics_plot.stat().st_size > 10_000
    assert result.trajectory_plot.stat().st_size > 10_000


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
