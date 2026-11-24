"""Per-run analysis of an unattended MFGP SITL mission.

Reads the recorder output of ``docker.ros_timed_mission`` (report JSON, events
JSONL and ``--final-target-only`` posterior) plus the scenario, and writes:

* ``metrics.npz`` / ``summary.json``: coverage metrics on a 1 s grid, final
  posterior, per-host timing statistics;
* ``timing_cycles.csv``: every recorded callback inside the mission window;
* ``run_overview.png``, ``coverage_metrics.png`` and ``timing_cycles.png``.

Timing groups emulate the deployed hardware split: the ground-station laptop
runs the ``central`` node (sample service + MFGP); each robot runs its own
``ros_agent`` whose planner and command/CBF loops are reported together as
``planner`` and whose sampling loop is reported as ``sampling``.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
from pathlib import Path

import numpy as np
import yaml

from evaluation.multifidelity_metrics import (
    covered_probability_mass,
    footprint_normalized_coverage,
    maximum_density_mass_for_area,
    normalized_density,
    sector_footprint_area,
)
from src.core.deployment_scenario import build_scenario

# (band label, simulation-only flag, [(loop, component), ...]) for the laptop.
STATION_BANDS = (
    ("Sensor emulation (SITL only)", True, [("sample_request", "sensor_emulation")]),
    ("Sample ingest", False, [("sample_request", "ingest")]),
    ("Retention filter", False, [("central_tick", "retention_filter")]),
    ("MFGP fit (joint Cholesky)", False,
     [("central_tick", "gp_fit"), ("central_tick", "hyperparameter_fit")]),
    ("$f_H$ posterior on grid", False,
     [("central_tick", "posterior"), ("central_tick", "low_only_projection")]),
    ("Publish (target, responses)", False,
     [("central_tick", "publish"), ("sample_request", "publish")]),
    ("Frame registry", False, [("frame_registry", None)]),
    ("Other (scheduling, packets, status, lease)", False,
     [("central_tick", "other"), ("sample_request", "other"), ("status", None), ("lease", None)]),
)
STATION_VEHICLES = ("central", "frame_registry")
ROBOT_BANDS = (
    ("Planner (inputs + plan + command/CBF)", False,
     [("planner", None), ("command", None), ("target_input", None), ("peer_pose", None)]),
    ("Sampling", False, [("sampling", None)]),
)
STATION_COLORS = ("#c7c7c7", "#8c6bb1", "#e6ab02", "#d95f02", "#1b9e77", "#386cb0", "#a6761d",
                  "#999999")
ROBOT_COLORS = ("#d95f02", "#386cb0")


def load_run(run_dir):
    run_dir = Path(run_dir)
    report = json.loads((run_dir / "mission.json").read_text())
    events = [
        json.loads(line)
        for line in (run_dir / "mission.events.jsonl").read_text().splitlines()
        if line.strip()
    ]
    final = json.loads((run_dir / "mission.final_target.json").read_text())
    manifest = yaml.safe_load((run_dir / "scenario.yaml").read_text())
    return report, events, final, manifest


def mission_window(events):
    """Return ROS times (start_requested, hold_requested) of the mission."""
    start = stop = None
    for event in events:
        if event["topic"] != "mission_lifecycle":
            continue
        if event["data"]["event"] == "start_requested" and start is None:
            start = float(event["data"]["timestamp"])
        elif event["data"]["event"] == "hold_requested" and stop is None:
            stop = float(event["data"]["timestamp"])
    if start is None or stop is None or not stop > start:
        raise ValueError("recording has no complete mission window")
    return start, stop


def trajectories(events, vehicle_ids):
    """Recorded map-frame poses: vehicle -> (times, positions (n,e), headings)."""
    raw = {v: [] for v in vehicle_ids}
    for event in events:
        if event["topic"] != "pose":
            continue
        data = event["data"]
        if data.get("vehicle_id") in raw:
            raw[data["vehicle_id"]].append(
                (float(data["timestamp"]), *map(float, data["position"]), float(data["heading"]))
            )
    result = {}
    for vehicle, rows in raw.items():
        rows = np.asarray(sorted(set(rows)), dtype=float).reshape((-1, 4))
        result[vehicle] = (rows[:, 0], rows[:, 1:3], rows[:, 3])
    return result


def hold(times, values, grid):
    """Zero-order hold of samples onto ``grid``; before the first sample uses it."""
    times = np.asarray(times, dtype=float)
    if times.size == 0:
        raise ValueError("no samples to hold")
    index = np.searchsorted(times, grid, side="right") - 1
    return np.asarray(values)[np.clip(index, 0, times.size - 1)]


def truth_grid(manifest):
    """Truth query points (north, east), free mask and quadrature weights."""
    built = build_scenario(manifest)
    grid = manifest["map"]
    rows, cols = built.high_field.shape
    resolution = float(grid["resolution_m"])
    row, col = np.indices((rows, cols), dtype=float)
    points = np.column_stack(
        (
            (grid["origin_m"][0] + col * resolution).ravel(),
            (grid["origin_m"][1] + row * resolution).ravel(),
        )
    )
    free = ~built.obstacle_map.ravel().astype(bool)
    weights = np.full(points.shape[0], resolution**2)
    return built, points, built.high_field.ravel(), free, weights


def truth_image(manifest):
    """Truth as an image for ``pcolormesh(east, north, image)``.

    ``high_field[row, col]`` has north along columns and east along rows, so
    the image indexed ``[north, east]`` is its transpose.
    """
    built = build_scenario(manifest)
    grid = manifest["map"]
    res = float(grid["resolution_m"])
    north = grid["origin_m"][0] + np.arange(built.high_field.shape[1]) * res
    east = grid["origin_m"][1] + np.arange(built.high_field.shape[0]) * res
    return east, north, built.high_field.T


def coverage_metrics(manifest, paths, window, *, dt=1.0):
    """Locational cost H(t) and footprint-normalized coverage E_cov(t) of ground robots."""
    built, points, truth, free, weights = truth_grid(manifest)
    density = normalized_density(np.where(free, truth, 0.0), weights)
    ground = [v for v in manifest["vehicles"] if v["role"] == "ground"]
    sensor = ground[0]["sensor"]
    fov, radius = float(sensor["fov_degrees"]), float(sensor["range_m"])
    area = len(ground) * sector_footprint_area(fov_degrees=fov, sensing_range=radius)
    oracle = maximum_density_mass_for_area(
        density, weights, area_budget=min(area, float(np.sum(weights[free]))), free_mask=free
    )
    start, stop = window
    grid = np.arange(start, stop + 1e-9, dt)
    states = np.stack(
        [
            np.column_stack(
                (hold(paths[v["id"]][0], paths[v["id"]][1], grid),
                 hold(paths[v["id"]][0], paths[v["id"]][2], grid))
            )
            for v in ground
        ],
        axis=1,
    )  # (time, robot, [north, east, heading])
    cost = np.empty(grid.size)
    coverage = np.empty(grid.size)
    for k, state in enumerate(states):
        squared = np.sum((points[:, None, :] - state[None, :, :2]) ** 2, axis=2)
        cost[k] = float(np.sum(np.min(squared, axis=1) * density * weights))
        mass = covered_probability_mass(
            points, density, weights, state, fov_degrees=fov, sensing_range=radius
        )
        coverage[k] = footprint_normalized_coverage(min(mass, oracle), oracle)
    return dict(time_s=grid - start, locational_cost=cost, coverage_effectiveness=coverage,
                oracle_mass=oracle)


def timing_rows(events, window):
    """Unique cycle-timing records whose callback started inside the window."""
    start, stop = window
    seen, rows = set(), []
    for event in events:
        if event["topic"] != "cycle_timing":
            continue
        row = event["data"]
        key = (row["vehicle_id"], row["loop"], row["session"], row["sequence"])
        if key in seen or not start <= row["timestamp"] <= stop:
            continue
        seen.add(key)
        rows.append(row)
    rows.sort(key=lambda r: r["timestamp"])
    return rows


def band_contributions(rows, bands, vehicles):
    """Per band: arrays (timestamp, seconds) of every contribution on ``vehicles``."""
    result = {}
    for label, _, parts in bands:
        times, seconds = [], []
        for row in rows:
            if row["vehicle_id"] not in vehicles:
                continue
            for loop, component in parts:
                if row["loop"] != loop:
                    continue
                if component is None:
                    value = row["duration_s"]
                else:
                    components = row.get("components")
                    if components is None:
                        # A callback that reported no components is unattributed.
                        value = row["duration_s"] if component == "other" else 0.0
                    else:
                        value = components.get(component, 0.0)
                if value:
                    times.append(row["timestamp"])
                    seconds.append(value)
        result[label] = (np.asarray(times, dtype=float), np.asarray(seconds, dtype=float))
    return result


def cumulative(contributions, grid, *, per=1):
    """Cumulative seconds of each band evaluated on absolute times ``grid``."""
    out = {}
    for label, (times, seconds) in contributions.items():
        if times.size == 0:
            out[label] = np.zeros(np.shape(grid))
            continue
        order = np.argsort(times, kind="stable")
        times, total = times[order], np.cumsum(seconds[order])
        index = np.searchsorted(times, grid, side="right") - 1
        out[label] = np.where(index >= 0, total[np.clip(index, 0, None)], 0.0) / per
    return out


def missing_sequences(rows):
    groups = {}
    for row in rows:
        groups.setdefault((row["vehicle_id"], row["loop"], row["session"]), []).append(
            row["sequence"]
        )
    return {
        f"{v}/{l}": int(max(s) - min(s) + 1 - len(set(s)))
        for (v, l, _), s in groups.items()
    }


def _distribution(values):
    values = np.asarray(values, dtype=float)
    if values.size == 0:
        return None
    return dict(n=int(values.size), mean_ms=1e3 * float(values.mean()),
                p50_ms=1e3 * float(np.percentile(values, 50)),
                p95_ms=1e3 * float(np.percentile(values, 95)),
                p99_ms=1e3 * float(np.percentile(values, 99)),
                max_ms=1e3 * float(values.max()))


def timing_summary(rows, manifest, window):
    duration = window[1] - window[0]
    ground = [v["id"] for v in manifest["vehicles"] if v["role"] == "ground"]
    aerial = [v["id"] for v in manifest["vehicles"] if v["role"] == "aerial"]
    hosts = {"ground_station": (list(STATION_VEHICLES), STATION_BANDS)}
    hosts.update({v: ([v], ROBOT_BANDS) for v in ground + aerial})
    summary = {}
    for host, (vehicles, bands) in hosts.items():
        contributions = band_contributions(rows, bands, vehicles)
        totals = {label: float(np.sum(s)) for label, (_, s) in contributions.items()}
        real = sum(t for (label, sim, _), t in zip(bands, totals.values()) if not sim)
        host_rows = [r for r in rows if r["vehicle_id"] in vehicles]
        loops = {}
        for loop in sorted({r["loop"] for r in host_rows}):
            loop_rows = [r for r in host_rows if r["loop"] == loop]
            loops[loop] = dict(
                period_s=loop_rows[0]["period_s"],
                duration=_distribution([r["duration_s"] for r in loop_rows]),
                cpu=_distribution([r.get("cpu_s", math.nan) for r in loop_rows
                                   if r.get("cpu_s") is not None]),
                compute_overruns=int(sum(r["duration_s"] > r["period_s"] for r in loop_rows)),
                failed=int(sum(r["failed"] for r in loop_rows)),
            )
        updates = [r for r in host_rows if r["loop"] == "central_tick"
                   and (r.get("components") or {}).get("gp_fit")]
        if updates:
            loops["central_tick_with_model_update"] = dict(
                duration=_distribution([r["duration_s"] for r in updates]),
                gp_fit=_distribution([r["components"]["gp_fit"] for r in updates]),
                posterior=_distribution([r["components"].get("posterior", 0.0) for r in updates]),
                retention_filter=_distribution(
                    [r["components"].get("retention_filter", 0.0) for r in updates]),
            )
        summary[host] = dict(
            band_seconds=totals,
            total_seconds=float(sum(totals.values())),
            total_seconds_excluding_sitl_only=float(real),
            mean_core_utilization=float(real / duration),
            loops=loops,
        )
    return summary


def _draw_obstacles(ax, manifest):
    import matplotlib.patches as patches

    for circle in manifest["map"]["obstacles"]["circles"]:
        north, east = circle["center_m"]
        ax.add_patch(patches.Circle((east, north), circle["radius_m"], facecolor="#555555",
                                    edgecolor="black", alpha=0.75, zorder=3))


def plot_overview(path, manifest, paths, window, final):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    built, points, truth, free, _ = truth_grid(manifest)
    target = final["target"]
    shape = tuple(target["shape"])
    query = np.asarray(target["query_points"], dtype=float).reshape((*shape, 2))
    mean = np.asarray(target["high_mean"], dtype=float).reshape(shape)
    variance = np.asarray(target["high_variance"], dtype=float).reshape(shape)
    # Truth at posterior query points (nearest truth cell).
    grid = manifest["map"]
    res = float(grid["resolution_m"])
    col = np.clip(np.rint((query[..., 0] - grid["origin_m"][0]) / res).astype(int), 0,
                  built.high_field.shape[1] - 1)
    row = np.clip(np.rint((query[..., 1] - grid["origin_m"][1]) / res).astype(int), 0,
                  built.high_field.shape[0] - 1)
    truth_on_query = built.high_field[row, col]
    east, north, truth_im = truth_image(manifest)
    vmax = max(float(truth.max()), float(mean.max()))
    fig, axes = plt.subplots(2, 2, figsize=(11.5, 10), layout="constrained")
    panels = (
        (axes[0, 0], east, north, truth_im, "Ground truth $f_H$ and trajectories",
         "viridis", 0, vmax, "Field value"),
        (axes[0, 1], query[..., 1], query[..., 0], mean, "Final posterior mean of $f_H$",
         "viridis", 0, vmax, "Field value"),
        (axes[1, 0], query[..., 1], query[..., 0], variance, "Final posterior variance of $f_H$",
         "magma", 0, None, "Variance"),
        (axes[1, 1], query[..., 1], query[..., 0], np.abs(mean - truth_on_query),
         "Final absolute error |mean - truth|", "Reds", 0, None, "Absolute error"),
    )
    start, stop = window
    for ax, x, y, values, title, cmap, vmin, vtop, label in panels:
        image = ax.pcolormesh(x, y, values, shading="nearest", cmap=cmap, vmin=vmin, vmax=vtop)
        fig.colorbar(image, ax=ax, label=label, shrink=0.85)
        _draw_obstacles(ax, manifest)
        for i, vehicle in enumerate(manifest["vehicles"]):
            times, positions, _ = paths[vehicle["id"]]
            inside = (times >= start) & (times <= stop)
            if not np.any(inside):
                continue
            p = positions[inside]
            aerial = vehicle["role"] == "aerial"
            color = "#ff7f0e" if aerial else ("#ffffff", "#00e5ff", "#ff4fd8")[i % 3]
            ax.plot(p[:, 1], p[:, 0], color=color, lw=1.6, zorder=4,
                    label=f"{vehicle['id']} ({vehicle['role']})")
            ax.plot(p[0, 1], p[0, 0], marker="o", color=color, mec="black", ms=6, zorder=5)
            ax.plot(p[-1, 1], p[-1, 0], marker="^" if aerial else "s", color=color,
                    mec="black", ms=7, zorder=5)
        ax.set(title=title, xlabel="East (m)", ylabel="North (m)", aspect="equal",
               xlim=(east[0], east[-1]), ylim=(north[0], north[-1]))
    axes[0, 0].legend(fontsize=7, loc="upper left", framealpha=0.8)
    fig.suptitle(f"{manifest['scenario_id']}: mission {stop - start:.0f} s "
                 "(circle = start, square/triangle = end)")
    fig.savefig(path, dpi=140)
    plt.close(fig)


def plot_coverage(path, metrics, title):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(2, 1, figsize=(8, 6), sharex=True, layout="constrained")
    axes[0].plot(metrics["time_s"], metrics["locational_cost"], color="#d95f02")
    axes[0].set(ylabel="Locational cost $H(t)$ (m$^2$)", title=title)
    axes[1].plot(metrics["time_s"], metrics["coverage_effectiveness"], color="#1b9e77")
    axes[1].set(ylabel="Coverage effectiveness $E_{cov}(t)$", xlabel="Mission time (s)",
                ylim=(0, 1))
    for ax in axes:
        ax.grid(alpha=0.25)
    fig.savefig(path, dpi=140)
    plt.close(fig)


def plot_timing_cycles(path, rows, manifest, window):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    start, _ = window
    fig, axes = plt.subplots(2, 2, figsize=(15, 9), layout="constrained")
    ticks = [r for r in rows if r["vehicle_id"] == "central" and r["loop"] == "central_tick"]
    station_other = [r for r in rows if r["vehicle_id"] in STATION_VEHICLES
                     and r["loop"] in ("frame_registry", "status", "lease")]
    updates = [r for r in ticks if (r.get("components") or {}).get("gp_fit") is not None]
    ax = axes[0, 0]
    if updates:
        t = np.asarray([r["timestamp"] for r in updates]) - start
        names = [("retention_filter", "Retention filter", STATION_COLORS[2]),
                 ("gp_fit", "MFGP fit (joint Cholesky)", STATION_COLORS[3]),
                 ("posterior", "$f_H$ posterior on grid", STATION_COLORS[4]),
                 ("publish", "Publish target", STATION_COLORS[5]),
                 ("other", "Other", STATION_COLORS[7])]
        # Continuous stacked lines through the update points (linear between updates).
        values = [1e3 * np.asarray([r["components"].get(k, 0.0) for r in updates])
                  for k, _, _ in names]
        ax.stackplot(t, *values, labels=[l for _, l, _ in names],
                     colors=[c for _, _, c in names], alpha=0.85, linewidth=0)
        ax.plot(t, 1e3 * np.asarray([r["duration_s"] for r in updates]), color="black",
                lw=1.0, label="Total update duration")
        handles, legend = ax.get_legend_handles_labels()
        ax.legend(handles[::-1], legend[::-1], fontsize=7, loc="upper left")
    ax.set(title=f"Laptop: central update cycles with a model fit (n={len(updates)})",
           xlabel="Mission time (s)", ylabel="Duration per update (ms)")
    ax = axes[0, 1]
    requests = [r for r in rows if r["vehicle_id"] == "central" and r["loop"] == "sample_request"]
    idle = [r for r in ticks if r not in updates]
    for series, label, color in ((idle, "central_tick without MFGP fit (idle or all samples filtered)", "#999999"),
                                 (requests, "sample_request handling", "#8c6bb1"),
                                 (station_other, "frame registry / status / lease", "#a6761d")):
        if series:
            ax.scatter(np.asarray([r["timestamp"] for r in series]) - start,
                       [1e3 * r["duration_s"] for r in series], s=4, label=label, color=color)
    ax.set(title="Laptop: other callbacks", xlabel="Mission time (s)", ylabel="Duration (ms)",
           yscale="log")
    ax.legend(fontsize=7)
    for ax, role in ((axes[1, 0], "ground"), (axes[1, 1], "aerial")):
        vehicles = [v["id"] for v in manifest["vehicles"] if v["role"] == role]
        for loop, color in (("planner", "#d95f02"), ("command", "#e6ab02"),
                            ("target_input", "#7570b3"), ("peer_pose", "#66a61e"),
                            ("sampling", "#386cb0")):
            series = [r for r in rows if r["vehicle_id"] in vehicles and r["loop"] == loop]
            if series:
                ax.scatter(np.asarray([r["timestamp"] for r in series]) - start,
                           [1e3 * r["duration_s"] for r in series], s=3, color=color,
                           alpha=0.6, label=f"{loop} ({len(series)} cycles)")
        ax.set(title=f"{role.capitalize()} robot{'s' if len(vehicles) > 1 else ''} "
                     f"({', '.join(vehicles)}): per-cycle callback duration",
               xlabel="Mission time (s)", ylabel="Duration (ms)", yscale="log")
        ax.legend(fontsize=7, markerscale=3)
    for ax in axes.ravel():
        ax.grid(alpha=0.25, which="both")
    fig.suptitle("Per-cycle computation time (every recorded callback in the mission window)")
    fig.savefig(path, dpi=140)
    plt.close(fig)


def container_cpu(path):
    """Mean/max whole-container CPU percent sampled by ``docker stats`` (100 = one core)."""
    if not Path(path).exists():
        return None
    samples = {}
    for line in Path(path).read_text().splitlines():
        if line.strip():
            row = json.loads(line)
            samples.setdefault(row["Name"], []).append(float(row["CPUPerc"].rstrip("%")))
    return {name: dict(n=len(v), mean_percent=float(np.mean(v)), max_percent=float(np.max(v)))
            for name, v in sorted(samples.items())}


def analyze(run_dir):
    run_dir = Path(run_dir)
    report, events, final, manifest = load_run(run_dir)
    window = mission_window(events)
    ids = [v["id"] for v in manifest["vehicles"]]
    paths = trajectories(events, ids)
    metrics = coverage_metrics(manifest, paths, window)
    rows = timing_rows(events, window)
    timing = timing_summary(rows, manifest, window)
    missing = missing_sequences(rows)
    target = final["target"]
    np.savez_compressed(
        run_dir / "metrics.npz",
        **{k: v for k, v in metrics.items()},
        final_query_points=np.asarray(target["query_points"]),
        final_shape=np.asarray(target["shape"]),
        final_high_mean=np.asarray(target["high_mean"]),
        final_high_variance=np.asarray(target["high_variance"]),
        **{f"path_{v}_{k}": a for v, p in paths.items()
           for k, a in zip(("time", "position", "heading"), p)},
    )
    with (run_dir / "timing_cycles.csv").open("w", newline="") as stream:
        names = sorted({c for r in rows for c in (r.get("components") or {})})
        counts = sorted({c for r in rows for c in (r.get("counts") or {})})
        writer = csv.writer(stream)
        writer.writerow(["mission_time_s", "vehicle_id", "loop", "sequence", "period_s",
                         "duration_s", "cpu_s", "failed", *[f"component_{n}_s" for n in names],
                         *[f"count_{n}" for n in counts]])
        for r in rows:
            c = r.get("components") or {}
            writer.writerow([f"{r['timestamp'] - window[0]:.6f}", r["vehicle_id"], r["loop"],
                             r["sequence"], r["period_s"], r["duration_s"], r.get("cpu_s"),
                             int(r["failed"]), *[c.get(n, "") for n in names],
                             *[(r.get("counts") or {}).get(n, "") for n in counts]])
    summary = dict(
        scenario_id=manifest["scenario_id"],
        mission=report.get("mission"),
        window_s=window[1] - window[0],
        final_target_captured_at_hold=final.get("captured_at_hold_request"),
        final_posterior_version=target.get("version"),
        final_locational_cost=float(metrics["locational_cost"][-1]),
        time_average_locational_cost=float(np.mean(metrics["locational_cost"])),
        final_coverage_effectiveness=float(metrics["coverage_effectiveness"][-1]),
        time_average_coverage_effectiveness=float(np.mean(metrics["coverage_effectiveness"])),
        timing=timing,
        timing_records=len(rows),
        missing_sequences_in_window=missing,
        pose_samples={v: int(np.sum((p[0] >= window[0]) & (p[0] <= window[1])))
                      for v, p in paths.items()},
        start_positions={v: p[1][0].tolist() for v, p in paths.items() if p[0].size},
        container_cpu=container_cpu(run_dir / "docker_stats.jsonl"),
    )
    (run_dir / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    plot_overview(run_dir / "run_overview.png", manifest, paths, window, final)
    plot_coverage(run_dir / "coverage_metrics.png", metrics, manifest["scenario_id"])
    plot_timing_cycles(run_dir / "timing_cycles.png", rows, manifest, window)
    return summary


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run_dir", type=Path)
    args = parser.parse_args(argv)
    summary = analyze(args.run_dir)
    print(json.dumps({k: summary[k] for k in (
        "final_locational_cost", "final_coverage_effectiveness", "timing_records",
        "missing_sequences_in_window")}, indent=2))


if __name__ == "__main__":
    main()
