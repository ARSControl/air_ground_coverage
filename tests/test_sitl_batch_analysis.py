"""Batch SITL analysis on a deterministic synthetic recording."""

import json
from pathlib import Path

import numpy as np
import pytest
import yaml

from docker.sitl_batch_scenarios import generate
from evaluation import sitl_batch_analysis as analysis


def _event(topic, t, data):
    return {"topic": topic, "received_at": t, "data": data}


def _timing(vehicle, loop, seq, t, duration, period, components=None):
    row = dict(vehicle_id=vehicle, loop=loop, session="s", sequence=seq, timestamp=t,
               period_s=period, duration_s=duration, cpu_s=duration, interval_s=None,
               failed=False)
    if components is not None:
        row["components"] = components
    return row


@pytest.fixture
def run_dir(tmp_path):
    base = yaml.safe_load(Path("docker/scenarios/sitl_three_drone.yaml").read_text())
    manifest, starts = generate(2, base)
    (tmp_path / "scenario.yaml").write_text(yaml.safe_dump(manifest))
    t0 = 1000.0
    events = [_event("mission_lifecycle", t0, dict(event="start_requested", timestamp=t0))]
    for k in range(21):
        t = t0 + k
        for vid, start in starts.items():
            events.append(_event("pose", t, dict(vehicle_id=vid, timestamp=t,
                                                 position=[start[0] + 0.1 * k, start[1]],
                                                 heading=0.0)))
        components = dict(gp_fit=0.004, posterior=0.002, other=0.001) if k % 2 == 0 else None
        events.append(_event("cycle_timing", t, _timing("central", "central_tick", k, t,
                                                        0.007 if components else 0.0005,
                                                        0.1, components)))
        events.append(_event("cycle_timing", t, _timing(
            "central", "sample_request", k, t, 0.003, 0.5,
            dict(sensor_emulation=0.002, ingest=0.0005, publish=0.0003, other=0.0002))))
        events.append(_event("cycle_timing", t, _timing("frame_registry", "frame_registry",
                                                        k, t, 0.0004, 0.25)))
        for vid in starts:
            events.append(_event("cycle_timing", t, _timing(vid, "target_input", k, t, 0.005, 1.0)))
            events.append(_event("cycle_timing", t, _timing(vid, "planner", k, t, 0.01, 0.5)))
            events.append(_event("cycle_timing", t, _timing(vid, "command", k, t, 0.001, 0.05)))
            events.append(_event("cycle_timing", t, _timing(vid, "sampling", k, t, 0.002, 0.5)))
    # Duplicate record and one outside the window must be ignored.
    events.append(events[2])
    events.append(_event("cycle_timing", t0 + 50, _timing("central", "central_tick", 99,
                                                           t0 + 50, 5.0, 0.1)))
    events.append(_event("mission_lifecycle", t0 + 20,
                         dict(event="hold_requested", timestamp=t0 + 20)))
    (tmp_path / "mission.events.jsonl").write_text("\n".join(json.dumps(e) for e in events))
    (tmp_path / "mission.json").write_text(json.dumps({"mission": {"success": True}}))
    xs = np.linspace(-5, 5, 3)
    query = np.array([[a, b] for a in xs for b in xs])
    target = dict(shape=[3, 3], query_points=query.tolist(), high_mean=[0.1] * 9,
                  high_variance=[0.01] * 9, version=7)
    (tmp_path / "mission.final_target.json").write_text(
        json.dumps(dict(target=target, captured_at_hold_request=True)))
    return tmp_path


def test_hold_is_zero_order():
    grid = np.array([0.0, 0.5, 1.0, 2.5, 9.0])
    assert analysis.hold([0.0, 1.0, 2.0], [10, 11, 12], grid).tolist() == [10, 10, 11, 12, 12]


def test_analyze_metrics_and_timing(run_dir):
    summary = analysis.analyze(run_dir)
    assert summary["window_s"] == pytest.approx(20.0)
    assert summary["timing_records"] == 21 * (3 + 4 * 4)
    assert all(v == 0 for v in summary["missing_sequences_in_window"].values())
    station = summary["timing"]["ground_station"]
    bands = station["band_seconds"]
    assert bands["MFGP fit (joint Cholesky)"] == pytest.approx(11 * 0.004)
    assert bands["$f_H$ posterior on grid"] == pytest.approx(11 * 0.002)
    assert bands["Sensor emulation (SITL only)"] == pytest.approx(21 * 0.002)
    # Ticks without components are counted entirely as "other".
    assert bands["Other (scheduling, packets, status, lease)"] == pytest.approx(
        11 * 0.001 + 10 * 0.0005 + 21 * 0.0002)
    assert bands["Frame registry"] == pytest.approx(21 * 0.0004)
    expected_total = 11 * 0.007 + 10 * 0.0005 + 21 * 0.003 + 21 * 0.0004
    assert station["total_seconds"] == pytest.approx(expected_total)
    assert station["total_seconds_excluding_sitl_only"] == pytest.approx(
        expected_total - 21 * 0.002)
    robot = summary["timing"]["uav_1"]["band_seconds"]
    assert robot["Planner (inputs + plan + command/CBF)"] == pytest.approx(21 * 0.016)
    assert robot["Sampling"] == pytest.approx(21 * 0.002)
    metrics = np.load(run_dir / "metrics.npz")
    assert metrics["time_s"].size == 21
    assert np.all((metrics["coverage_effectiveness"] >= 0)
                  & (metrics["coverage_effectiveness"] <= 1))
    assert np.all(metrics["locational_cost"] > 0)
    for name in ("run_overview.png", "coverage_metrics.png", "timing_cycles.png",
                 "timing_cycles.csv"):
        assert (run_dir / name).stat().st_size > 0


def test_cumulative_flow_ends_at_band_totals():
    contributions = {"a": (np.array([1.0, 2.0, 3.0]), np.array([0.1, 0.2, 0.3]))}
    curve = analysis.cumulative(contributions, np.array([0.5, 1.0, 2.5, 3.0]))["a"]
    assert curve == pytest.approx([0.0, 0.1, 0.3, 0.6])


def test_locational_cost_matches_bruteforce(run_dir):
    manifest = yaml.safe_load((run_dir / "scenario.yaml").read_text())
    _, events = None, [json.loads(l) for l in (run_dir / "mission.events.jsonl").read_text().splitlines()]
    window = analysis.mission_window(events)
    paths = analysis.trajectories(events, [v["id"] for v in manifest["vehicles"]])
    metrics = analysis.coverage_metrics(manifest, paths, window)
    _, points, truth, free, weights = analysis.truth_grid(manifest)
    density = np.where(free, truth, 0.0)
    density = density / np.sum(density * weights)
    ground = np.array([paths[v][1][0] for v in ("uav_1", "uav_2", "uav_3")])
    expected = sum(min(np.sum((q - g) ** 2) for g in ground) * d * w
                   for q, d, w in zip(points, density, weights))
    assert metrics["locational_cost"][0] == pytest.approx(expected)


def test_batch_summary_pools_runs(run_dir, tmp_path_factory):
    import shutil

    from evaluation import sitl_batch_summary

    batch = tmp_path_factory.mktemp("batch")
    for name in ("seed_0001", "seed_0002"):
        shutil.copytree(run_dir, batch / name)
        analysis.analyze(batch / name)
    sitl_batch_summary.main([str(batch)])
    summary = json.loads((batch / "batch_summary.json").read_text())
    assert summary["runs"] == ["seed_0001", "seed_0002"]
    stats = summary["statistics"]["final_coverage_effectiveness"]
    assert stats["n"] == 2 and stats["std"] == pytest.approx(0.0)
    for name in ("batch_runs.csv", "batch_coverage.png", "batch_timing.png"):
        assert (batch / name).stat().st_size > 0


def test_truth_image_peak_is_drawn_at_component_center():
    base = yaml.safe_load(Path("docker/scenarios/sitl_three_drone.yaml").read_text())
    manifest, _ = generate(11, base)
    component = manifest["field"]["components"][1]
    manifest["field"]["components"] = [dict(component, amplitude=1.0)]
    east, north, image = analysis.truth_image(manifest)
    assert image.shape == (north.size, east.size)
    i, j = np.unravel_index(np.argmax(image), image.shape)
    assert abs(north[i] - component["center_m"][0]) <= 0.5 + 1e-9
    assert abs(east[j] - component["center_m"][1]) <= 0.5 + 1e-9


def test_publication_pdfs_use_truetype_fonts(run_dir, tmp_path_factory):
    import shutil

    import matplotlib

    from evaluation import plot_sitl_batch_publication as publication

    batch = tmp_path_factory.mktemp("paper_batch")
    for name in ("seed_0001", "seed_0002", "seed_0003"):
        shutil.copytree(run_dir, batch / name)
        analysis.analyze(batch / name)
    out = batch / "paper"
    publication.main([str(batch), "--exclude", "seed_0002", "--output-dir", str(out)])
    assert matplotlib.rcParams["pdf.fonttype"] == 42
    record = json.loads((out / "publication_figures.json").read_text())
    assert record["runs"] == ["seed_0001", "seed_0003"]
    assert {p.name for p in out.glob("*.pdf")} == {
        "laptop_update_components.pdf", "laptop_update_per_run.pdf",
        "ground_robot_cycles.pdf", "aerial_robot_cycles.pdf",
        "locational_cost.pdf", "coverage_effectiveness.pdf"}
