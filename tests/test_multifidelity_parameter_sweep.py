"""Contracts for the proposed-method-only reviewer parameter sweep."""

from __future__ import annotations

import json
import os
from pathlib import Path
import subprocess
import sys

import numpy as np
import pytest
import yaml

from evaluation.multifidelity_parameter_sweep import (
    EVALUATED_KIND,
    load_sweep_definition,
    plot_parameter_metric_effects,
    plot_parameter_metric_overview,
    resolve_conditions,
)
from evaluation.multifidelity_ablation_io import load_archive
from evaluation.run_multifidelity_parameter_sweep import run_parameter_sweep_pipeline


def _flatten(value, prefix=""):
    if isinstance(value, dict):
        for key, child in value.items():
            yield from _flatten(child, f"{prefix}.{key}" if prefix else str(key))
    else:
        yield prefix, value


def _changed_paths(reference: dict, other: dict) -> set[str]:
    left, right = dict(_flatten(reference)), dict(_flatten(other))
    return {
        path for path in left.keys() | right.keys() if left.get(path) != right.get(path)
    } - {path for path in left.keys() | right.keys() if path.startswith("parameter_condition")}


def test_production_sweep_declares_decoupled_range_and_fov_factors(
    tmp_path: Path,
) -> None:
    definition = load_sweep_definition("configs/multifidelity_parameter_sweep.yaml")

    assert tuple(definition.factors) == (
        "environment_size",
        "team_composition",
        "duration",
        "obstacle_density",
        "aerial_range",
        "ground_range",
        "ground_fov",
        "measurement_noise",
    )
    conditions = resolve_conditions(definition, tmp_path)
    documents = {}
    for item in conditions:
        with item.config_path.open(encoding="utf-8") as stream:
            documents[(item.factor, item.label)] = yaml.safe_load(stream)

    def values(factor):
        return [
            (
                doc["aerial"]["sensor"]["fov_depth"],
                doc["ground"]["sensor"]["fov_depth"],
                doc["ground"]["sensor"]["fov_degrees"],
            )
            for (name, _), doc in documents.items()
            if name == factor
        ]

    diagonal = float(np.hypot(50, 50))
    assert values("aerial_range") == [(5.0, 5.0, 90.0), (10.0, 5.0, 90.0), (diagonal, 5.0, 90.0)]
    assert values("ground_range") == [(10.0, 2.5, 90.0), (10.0, 5.0, 90.0), (10.0, 10.0, 90.0)]
    assert values("ground_fov") == [(10.0, 5.0, 90.0), (10.0, 5.0, 180.0), (10.0, 5.0, 360.0)]
    full = next(item for item in conditions if item.factor == "aerial_range" and item.resolved_value["covers_full_environment"])
    assert full.resolved_value["aerial_range"] >= diagonal
    assert full.resolved_value["covers_full_environment"] is True
    assert not any(item.factor == "sensing_range" for item in conditions)


def test_range_and_fov_levels_change_only_their_own_parameter(tmp_path: Path) -> None:
    definition = load_sweep_definition("configs/multifidelity_parameter_sweep.yaml")
    conditions = resolve_conditions(definition, tmp_path)
    documents = {}
    for item in conditions:
        with item.config_path.open(encoding="utf-8") as stream:
            documents[(item.factor, item.label)] = (item, yaml.safe_load(stream))
    allowed = {
        "aerial_range": {"aerial.sensor.fov_depth"},
        "ground_range": {"ground.sensor.fov_depth"},
        "ground_fov": {"ground.sensor.fov_degrees"},
    }
    for factor, paths in allowed.items():
        factor_items = [pair for (name, _), pair in documents.items() if name == factor]
        reference = next(
            doc for item, doc in factor_items
            if any(level.get("reference") is True and level["label"] == item.label
                   for level in definition.factors[factor])
        )
        for item, doc in factor_items:
            assert _changed_paths(reference, doc) <= paths


def test_range_and_fov_display_labels_show_actual_values() -> None:
    from evaluation.multifidelity_parameter_sweep import parameter_display_label

    def label(factor, value):
        return parameter_display_label({"factor": factor, "label": "x", "resolved_value": value})

    assert label("aerial_range", {"aerial_range": 5.0}) == r"$R_a=5$"
    assert label("aerial_range", {"aerial_range": 70.71067811865476, "covers_full_environment": True}) == r"$R_a=\mathrm{full}$"
    assert label("ground_range", {"ground_range": 2.5}) == r"$R_g=2.5$"
    assert label("ground_fov", {"ground_fov_degrees": 180.0}) == r"$\alpha_g=180^\circ$"
    assert parameter_display_label({"factor": "duration", "label": "long_60s", "resolved_value": {}}) == "long_60s"


def test_sweep_rejects_the_retired_coupled_sensing_range_factor(tmp_path: Path) -> None:
    definition = load_sweep_definition("configs/multifidelity_parameter_sweep.yaml")
    document = yaml.safe_load(Path("configs/multifidelity_parameter_sweep.yaml").read_text())
    document["parameter_sweep"]["factors"]["sensing_range"] = [
        {"label": "a"}, {"label": "b", "reference": True}
    ]
    path = tmp_path / "bad.yaml"
    document["base_config"] = str(definition.base_config_path)
    path.write_text(yaml.safe_dump(document))
    with pytest.raises(ValueError, match="unknown=\\['sensing_range'\\]"):
        load_sweep_definition(path)


def test_ground_fov_changes_archived_fov_and_evaluator_footprint(tmp_path: Path) -> None:
    output = tmp_path / "sweep"
    result = run_parameter_sweep_pipeline(
        "configs/multifidelity_parameter_sweep_smoke.yaml", output,
        factors=("ground_fov",), episodes=1, bootstrap_samples=20, progress=False,
    )
    manifest = json.loads(result.manifest.read_text())
    fovs = {}
    for condition in manifest["conditions"]:
        _, raw = load_archive(output / condition["raw_archive"],
                              expected_kind="multifidelity_comparison_raw")
        fovs[condition["label"]] = float(raw["ground_fov_degrees"])
    assert sorted(fovs.values()) == [90.0, 360.0]


def test_condition_resolution_changes_only_the_declared_factor(tmp_path: Path) -> None:
    definition = load_sweep_definition(
        "configs/multifidelity_parameter_sweep_smoke.yaml"
    )
    conditions = resolve_conditions(definition, tmp_path)
    duration = [item for item in conditions if item.factor == "duration"]
    assert [item.resolved_value["num_steps"] for item in duration] == [2, 4]
    for item in duration:
        with item.config_path.open(encoding="utf-8") as stream:
            document = yaml.safe_load(stream)
        assert document["map"]["size"] == [9, 9]
        assert document["aerial"]["simulation"]["num_agents"] == 1
        assert document["ground"]["simulation"]["num_agents"] == 1


def test_smoke_pipeline_runs_only_multifidelity_conditions(tmp_path: Path) -> None:
    output = tmp_path / "sweep"
    result = run_parameter_sweep_pipeline(
        "configs/multifidelity_parameter_sweep_smoke.yaml",
        output,
        factors=("ground_range",),
        episodes=1,
        bootstrap_samples=20,
        progress=False,
    )

    assert result.manifest.is_file()
    assert result.plots == (output / "plots" / "ground_range.png",)
    with result.manifest.open(encoding="utf-8") as stream:
        manifest = json.load(stream)
    assert manifest["method"] == "multifidelity"
    assert manifest["baselines_included"] is False
    assert len(manifest["conditions"]) == 2
    for condition in manifest["conditions"]:
        raw_path = output / condition["raw_archive"]
        evaluated_path = output / condition["evaluated_archive"]
        assert raw_path.is_file()
        metadata, values = load_archive(evaluated_path, expected_kind=EVALUATED_KIND)
        assert metadata["method"] == "multifidelity"
        assert values["final_nrmse"].shape == (1,)
        assert np.all(np.isfinite(values["final_nrmse"]))

    modification_times = {
        item["raw_archive"]: (output / item["raw_archive"]).stat().st_mtime_ns
        for item in manifest["conditions"]
    }
    reused = run_parameter_sweep_pipeline(
        "configs/multifidelity_parameter_sweep_smoke.yaml",
        output,
        factors=("ground_range",),
        episodes=1,
        bootstrap_samples=20,
        reuse_raw=True,
        progress=False,
    )
    assert reused.raw_archives == result.raw_archives
    assert modification_times == {
        item["raw_archive"]: (output / item["raw_archive"]).stat().st_mtime_ns
        for item in manifest["conditions"]
    }


def test_pipeline_rejects_unknown_factor(tmp_path: Path) -> None:
    with pytest.raises(ValueError, match="unknown factors"):
        run_parameter_sweep_pipeline(
            "configs/multifidelity_parameter_sweep_smoke.yaml",
            tmp_path,
            factors=("not_a_factor",),
            progress=False,
        )


def test_pipeline_cli_supports_direct_execution(tmp_path: Path) -> None:
    environment = os.environ.copy()
    environment["MPLCONFIGDIR"] = str(tmp_path / "mplconfig")
    completed = subprocess.run(
        [sys.executable, "evaluation/run_multifidelity_parameter_sweep.py", "--help"],
        cwd=Path.cwd(),
        env=environment,
        capture_output=True,
        text=True,
        check=False,
    )
    assert completed.returncode == 0, completed.stderr
    assert "--reuse-raw" in completed.stdout


def test_combined_metric_plots_use_all_selected_factors(tmp_path: Path) -> None:
    output = tmp_path / "sweep"
    result = run_parameter_sweep_pipeline(
        "configs/multifidelity_parameter_sweep_smoke.yaml",
        output,
        episodes=2,
        bootstrap_samples=20,
        progress=False,
    )
    with result.manifest.open(encoding="utf-8") as stream:
        manifest = json.load(stream)

    overview = plot_parameter_metric_overview(
        manifest["conditions"],
        output,
        tmp_path / "overview.png",
        metric="final_kl",
        bootstrap_samples=20,
    )
    effects = plot_parameter_metric_effects(
        manifest["conditions"],
        output,
        tmp_path / "effects.png",
        metric="final_kl",
        bootstrap_samples=20,
    )

    assert overview.is_file() and overview.stat().st_size > 10_000
    assert effects.is_file() and effects.stat().st_size > 10_000


def test_joint_effects_share_parameter_rows_and_preserve_metric_units(tmp_path, monkeypatch):
    import matplotlib.figure
    from evaluation.multifidelity_parameter_sweep import plot_parameter_joint_effects

    result = run_parameter_sweep_pipeline(
        "configs/multifidelity_parameter_sweep_smoke.yaml", tmp_path / "sweep",
        factors=("ground_range",), episodes=2, bootstrap_samples=20, progress=False,
    )
    manifest = json.loads(result.manifest.read_text())
    captured = []
    original = matplotlib.figure.Figure.savefig

    def capture(figure, *args, **kwargs):
        captured.append(figure)
        return original(figure, *args, **kwargs)

    monkeypatch.setattr(matplotlib.figure.Figure, "savefig", capture)
    destination = plot_parameter_joint_effects(
        manifest["conditions"], result.manifest.parent, tmp_path / "joint.png",
        bootstrap_samples=20,
    )
    assert destination.stat().st_size > 10_000
    axes = captured[0].axes
    assert len(axes) == 1
    assert len(axes[0].containers) == 2
    assert len({container.lines[0].get_color() for container in axes[0].containers}) == 2
    assert "Paired change" in axes[0].get_xlabel()
    assert [text.get_text() for text in axes[0].get_legend().get_texts()] == [
        "Coverage ↑", "KL ↓",
    ]


def test_joint_effects_can_exclude_nonreference_conditions_without_touching_data(tmp_path):
    import matplotlib.figure
    from evaluation.multifidelity_parameter_sweep import plot_parameter_joint_effects

    result = run_parameter_sweep_pipeline(
        "configs/multifidelity_parameter_sweep_smoke.yaml", tmp_path / "sweep",
        episodes=2, bootstrap_samples=20, progress=False,
    )
    manifest = json.loads(result.manifest.read_text())
    root = result.manifest.parent

    def render(exclude):
        captured = []
        original = matplotlib.figure.Figure.savefig
        matplotlib.figure.Figure.savefig = lambda fig, *a, **k: (captured.append(fig), original(fig, *a, **k))[1]
        try:
            plot_parameter_joint_effects(
                manifest["conditions"], root, tmp_path / "j.png",
                bootstrap_samples=20, exclude=exclude,
            )
        finally:
            matplotlib.figure.Figure.savefig = original
        return [t.get_text() for t in captured[0].axes[0].get_yticklabels()]

    full = render(())
    fewer = render(("duration:short",))
    assert len(fewer) == len(full) - 1
    with pytest.raises(ValueError, match="reference"):
        render(("duration:reference",))
    with pytest.raises(ValueError, match="no such condition"):
        render(("duration:nonexistent",))


def _record(factor, label, resolved, reference=False):
    return {"factor": factor, "label": label, "resolved_value": resolved, "reference": reference}


def test_level_labels_are_short_and_group_names_are_symbolic() -> None:
    from evaluation.multifidelity_parameter_sweep import (
        parameter_group_label,
        parameter_level_label,
    )

    cases = [
        (_record("environment_size", "small_30x30", {"size": [30, 30]}), "30×30"),
        (_record("team_composition", "A3_G7", {"aerial": 3, "ground": 7}), "A3/G7"),
        (_record("duration", "long_60s", {"duration_seconds": 60.0}), "60 s"),
        (_record("obstacle_density", "dense_15", {"count": 15}), "15"),
        (_record("aerial_range", "Ra_5", {"aerial_range": 5.0, "covers_full_environment": False}), "5"),
        (_record("aerial_range", "Ra_full", {"aerial_range": 70.7, "covers_full_environment": True}), "full"),
        (_record("ground_range", "Rg_2p5", {"ground_range": 2.5}), "2.5"),
        (_record("ground_fov", "fov_180", {"ground_fov_degrees": 180.0}), r"180$^\circ$"),
        (_record("measurement_noise", "low", {"low_variance": 0.01}), "low"),
    ]
    for record, expected in cases:
        assert parameter_level_label(record) == expected
    assert parameter_group_label("aerial_range") == r"$R_a$"
    assert parameter_group_label("ground_range") == r"$R_g$"
    assert parameter_group_label("ground_fov") == r"$\alpha_g$"
    assert parameter_group_label("environment_size") == "Size"


def test_grouped_effects_rows_and_two_panel_layouts(tmp_path):
    import matplotlib.figure
    from evaluation.multifidelity_parameter_sweep import (
        paired_effect_rows,
        plot_parameter_grouped_effects,
    )

    result = run_parameter_sweep_pipeline(
        "configs/multifidelity_parameter_sweep_smoke.yaml", tmp_path / "sweep",
        episodes=3, bootstrap_samples=20, progress=False,
    )
    manifest = json.loads(result.manifest.read_text())
    root = result.manifest.parent
    rows = paired_effect_rows(manifest["conditions"], root, "final_kl", bootstrap_samples=50)
    non_reference = [c for c in manifest["conditions"] if not c.get("reference")]
    assert len(rows) == len(non_reference)
    for row in rows:
        assert row["low"] <= row["mean"] <= row["high"]
        assert row["excludes_zero"] == (row["low"] > 0.0 or row["high"] < 0.0)

    captured = []
    original = matplotlib.figure.Figure.savefig
    matplotlib.figure.Figure.savefig = lambda fig, *a, **k: (captured.append(fig), original(fig, *a, **k))[1]
    try:
        for wide in (False, True):
            plot_parameter_grouped_effects(
                manifest["conditions"], root, tmp_path / f"g{int(wide)}.png",
                bootstrap_samples=20, wide=wide,
            )
    finally:
        matplotlib.figure.Figure.savefig = original
    captured_scaled = []
    matplotlib.figure.Figure.savefig = lambda fig, *a, **k: (captured_scaled.append(fig), original(fig, *a, **k))[1]
    try:
        plot_parameter_grouped_effects(
            manifest["conditions"], root, tmp_path / "g_scaled.png",
            bootstrap_samples=20, wide=True, label_scale=1.5,
        )
    finally:
        matplotlib.figure.Figure.savefig = original
    (scaled,) = captured_scaled
    base_size = captured[1].axes[1].get_xticklabels()[0].get_fontsize()
    assert scaled.axes[1].get_xticklabels()[0].get_fontsize() == pytest.approx(1.5 * base_size)
    assert scaled.axes[0].yaxis.label.get_fontsize() == pytest.approx(
        1.5 * captured[1].axes[0].yaxis.label.get_fontsize()
    )
    with pytest.raises(ValueError, match="label_scale"):
        plot_parameter_grouped_effects(
            manifest["conditions"], root, tmp_path / "bad.png",
            bootstrap_samples=20, label_scale=0.0,
        )
    narrow, wide_figure = captured
    assert len(narrow.axes) == 2 and len(wide_figure.axes) == 2
    assert narrow.get_size_inches()[0] == pytest.approx(3.5)
    assert wide_figure.get_size_inches()[0] > narrow.get_size_inches()[0]
    assert len(narrow.axes[0].get_xticks()) == len(rows)
    assert narrow.axes[0].get_shared_x_axes().joined(narrow.axes[0], narrow.axes[1])
    assert (tmp_path / "g0.png").stat().st_size > 5_000
    # every marker is filled: no per-point marker-fill distinction is drawn
    for axis in narrow.axes:
        for container in axis.containers:
            line = container.lines[0]
            assert line.get_markerfacecolor() == line.get_color()
