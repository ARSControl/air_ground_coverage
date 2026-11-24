"""Pool per-run SITL batch analyses into cross-run figures and a table.

Input: a batch folder written by ``docker/sitl_batch.py`` whose run folders
contain ``summary.json``, ``metrics.npz`` and ``timing_cycles.csv`` (from
``evaluation.sitl_batch_analysis``). Output in the batch folder:
``batch_runs.csv``, ``batch_summary.json``, ``batch_coverage.png`` and
``batch_timing.png``.
"""

from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path

import numpy as np
import yaml

from evaluation.sitl_batch_analysis import (
    ROBOT_BANDS,
    ROBOT_COLORS,
    STATION_BANDS,
    STATION_COLORS,
    STATION_VEHICLES,
)


def _rows_from_csv(path):
    rows = []
    with Path(path).open() as stream:
        for record in csv.DictReader(stream):
            components = {
                key[len("component_"):-2]: float(value)
                for key, value in record.items()
                if key.startswith("component_") and value not in ("", None)
            }
            row = dict(vehicle_id=record["vehicle_id"], loop=record["loop"],
                       timestamp=float(record["mission_time_s"]),
                       duration_s=float(record["duration_s"]))
            if components:
                row["components"] = components
            rows.append(row)
    return rows


def load_runs(batch_dir, exclude=()):
    runs = []
    for run_dir in sorted(Path(batch_dir).glob("seed_*")):
        if run_dir.name in exclude:
            continue
        needed = [run_dir / n for n in ("summary.json", "metrics.npz", "timing_cycles.csv",
                                        "scenario.yaml")]
        if not all(p.exists() for p in needed):
            continue
        summary = json.loads((run_dir / "summary.json").read_text())
        if not (summary.get("mission") or {}).get("success"):
            continue
        metrics = dict(np.load(run_dir / "metrics.npz"))
        manifest = yaml.safe_load((run_dir / "scenario.yaml").read_text())
        runs.append(dict(name=run_dir.name, summary=summary, metrics=metrics,
                         manifest=manifest, rows=_rows_from_csv(run_dir / "timing_cycles.csv")))
    if not runs:
        raise ValueError("no successful analysed runs in batch folder")
    return runs


def _hosts(manifest):
    ground = [v["id"] for v in manifest["vehicles"] if v["role"] == "ground"]
    aerial = [v["id"] for v in manifest["vehicles"] if v["role"] == "aerial"]
    return (
        ("Ground-station laptop", list(STATION_VEHICLES), STATION_BANDS, STATION_COLORS, 1),
        (f"Ground robots (mean per robot, n={len(ground)})", ground, ROBOT_BANDS,
         ROBOT_COLORS, len(ground)),
        ("Aerial robot", aerial, ROBOT_BANDS, ROBOT_COLORS, len(aerial)),
    )


def summarize(runs):
    length = min(r["metrics"]["time_s"].size for r in runs)
    time = runs[0]["metrics"]["time_s"][:length]
    cost = np.stack([r["metrics"]["locational_cost"][:length] for r in runs])
    coverage = np.stack([r["metrics"]["coverage_effectiveness"][:length] for r in runs])
    table = []
    for r in runs:
        s = r["summary"]
        row = dict(run=r["name"], window_s=s["window_s"],
                   final_locational_cost=s["final_locational_cost"],
                   time_average_locational_cost=s["time_average_locational_cost"],
                   final_coverage_effectiveness=s["final_coverage_effectiveness"],
                   time_average_coverage_effectiveness=s["time_average_coverage_effectiveness"])
        for host, values in s["timing"].items():
            row[f"{host}_core_utilization_percent"] = 100 * values["mean_core_utilization"]
        update = s["timing"]["ground_station"]["loops"].get("central_tick_with_model_update")
        if update:
            row["laptop_update_p50_ms"] = update["duration"]["p50_ms"]
            row["laptop_update_p95_ms"] = update["duration"]["p95_ms"]
            row["laptop_update_max_ms"] = update["duration"]["max_ms"]
        table.append(row)
    return dict(time=time, cost=cost, coverage=coverage, table=table)


def _stats(values):
    values = np.asarray(values, dtype=float)
    return dict(mean=float(values.mean()), std=float(values.std(ddof=1)) if values.size > 1 else 0.0,
                min=float(values.min()), max=float(values.max()), n=int(values.size))


def plot_coverage(path, pooled):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(2, 1, figsize=(8, 6.5), sharex=True, layout="constrained")
    for ax, key, label, color in ((axes[0], "cost", "Locational cost $H(t)$ (m$^2$)", "#d95f02"),
                                  (axes[1], "coverage", "Coverage effectiveness $E_{cov}(t)$",
                                   "#1b9e77")):
        values = pooled[key]
        for series in values:
            ax.plot(pooled["time"], series, color=color, alpha=0.18, lw=0.8)
        mean, std = values.mean(axis=0), values.std(axis=0)
        ax.fill_between(pooled["time"], mean - std, mean + std, color=color, alpha=0.25,
                        label="mean ± 1 std")
        ax.plot(pooled["time"], mean, color=color, lw=2.0, label=f"mean (n={len(values)})")
        ax.set(ylabel=label)
        ax.grid(alpha=0.25)
        ax.legend(fontsize=8)
    axes[1].set(xlabel="Mission time (s)", ylim=(0, 1))
    fig.suptitle("Coverage across batch runs")
    fig.savefig(path, dpi=140)
    plt.close(fig)


UPDATE_COMPONENTS = (
    ("retention_filter", "Retention filter", STATION_COLORS[2]),
    ("gp_fit", "MFGP fit (joint Cholesky)", STATION_COLORS[3]),
    ("posterior", "$f_H$ posterior on grid", STATION_COLORS[4]),
    ("publish", "Publish target", STATION_COLORS[5]),
    ("other", "Other", STATION_COLORS[7]),
)
ROBOT_LOOPS = (("planner", "#d95f02"), ("command", "#e6ab02"),
               ("target_input", "#7570b3"), ("peer_pose", "#66a61e"),
               ("sampling", "#386cb0"))


def update_series(rows, grid):
    """Per-component and total update duration (ms) of one run, linear on ``grid``.

    Only central ticks that ran an MFGP fit are updates; values between updates
    are linearly interpolated and held constant outside the first/last update.
    """
    updates = [r for r in rows if r["vehicle_id"] == "central" and r["loop"] == "central_tick"
               and "gp_fit" in (r.get("components") or {})]
    if len(updates) < 2:
        return None
    t = np.asarray([r["timestamp"] for r in updates])
    series = {key: np.interp(grid, t, 1e3 * np.asarray(
        [r["components"].get(key, 0.0) for r in updates])) for key, _, _ in UPDATE_COMPONENTS}
    series["total"] = np.interp(grid, t, 1e3 * np.asarray([r["duration_s"] for r in updates]))
    return series


def binned_quantiles(rows, vehicles, loop, edges):
    """Median, 5th and 95th percentile (ms) of per-cycle durations per time bin."""
    t = np.asarray([r["timestamp"] for r in rows if r["vehicle_id"] in vehicles
                    and r["loop"] == loop])
    d = 1e3 * np.asarray([r["duration_s"] for r in rows if r["vehicle_id"] in vehicles
                          and r["loop"] == loop])
    out = np.full((3, len(edges) - 1), np.nan)
    if t.size == 0:
        return out
    index = np.digitize(t, edges) - 1
    for b in range(len(edges) - 1):
        values = d[index == b]
        if values.size:
            out[:, b] = np.percentile(values, [50, 5, 95])
    return out


def plot_timing(path, runs, pooled):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    duration = float(pooled["time"][-1])
    grid = np.arange(0.0, duration + 1e-9, 1.0)
    manifest = runs[0]["manifest"]
    ground = [v["id"] for v in manifest["vehicles"] if v["role"] == "ground"]
    aerial = [v["id"] for v in manifest["vehicles"] if v["role"] == "aerial"]
    series = [s for s in (update_series(r["rows"], grid) for r in runs) if s is not None]
    fig, axes = plt.subplots(2, 2, figsize=(15, 9.5), layout="constrained")
    ax = axes[0, 0]
    if series:
        means = [np.mean([s[k] for s in series], axis=0) for k, _, _ in UPDATE_COMPONENTS]
        ax.stackplot(grid, *means, labels=[l for _, l, _ in UPDATE_COMPONENTS],
                     colors=[c for _, _, c in UPDATE_COMPONENTS], alpha=0.85, linewidth=0)
        ax.plot(grid, np.mean([s["total"] for s in series], axis=0), color="black", lw=1.0,
                label="Mean total")
        handles, labels = ax.get_legend_handles_labels()
        ax.legend(handles[::-1], labels[::-1], fontsize=7, loc="upper left")
    ax.set(title=f"Laptop: mean update duration by component ({len(series)} runs)",
           xlabel="Mission time (s)", ylabel="Duration per update (ms)")
    ax = axes[0, 1]
    if series:
        totals = np.stack([s["total"] for s in series])
        for row in totals:
            ax.plot(grid, row, color="#d95f02", alpha=0.2, lw=0.8)
        mean, std = totals.mean(axis=0), totals.std(axis=0)
        ax.fill_between(grid, mean - std, mean + std, color="#d95f02", alpha=0.25,
                        label="mean ± 1 std")
        ax.plot(grid, mean, color="#d95f02", lw=2.0, label="mean")
        ax.plot([], [], color="#d95f02", alpha=0.4, lw=0.8, label="individual runs")
        ax.legend(fontsize=8, loc="upper left")
    ax.set(title="Laptop: total update duration per run", xlabel="Mission time (s)",
           ylabel="Duration per update (ms)")
    edges = np.arange(0.0, duration + 5.0, 5.0)
    centers = 0.5 * (edges[:-1] + edges[1:])
    all_rows = [r for run in runs for r in run["rows"]]
    for ax, vehicles, title in ((axes[1, 0], ground, f"Ground robots ({len(ground)} per run)"),
                                (axes[1, 1], aerial, "Aerial robot")):
        for loop, color in ROBOT_LOOPS:
            q = binned_quantiles(all_rows, vehicles, loop, edges)
            if np.all(np.isnan(q)):
                continue
            ax.fill_between(centers, q[1], q[2], color=color, alpha=0.2, lw=0)
            ax.plot(centers, q[0], color=color, lw=1.6, label=loop)
        ax.set(title=f"{title}: per-cycle duration, median and 5-95% over runs (5 s bins)",
               xlabel="Mission time (s)", ylabel="Duration per cycle (ms)", yscale="log")
        ax.legend(fontsize=8)
    for ax in axes.ravel():
        ax.grid(alpha=0.25, which="both")
    fig.suptitle(f"Per-cycle computation time across {len(runs)} batch runs")
    fig.savefig(path, dpi=140)
    plt.close(fig)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("batch_dir", type=Path)
    parser.add_argument("--exclude", nargs="*", default=[],
                        help="run folder names to leave out, e.g. seed_0013")
    parser.add_argument("--output-dir", type=Path, default=None,
                        help="where pooled outputs go (default: the batch folder)")
    args = parser.parse_args(argv)
    runs = load_runs(args.batch_dir, set(args.exclude))
    out = args.output_dir or args.batch_dir
    out.mkdir(parents=True, exist_ok=True)
    pooled = summarize(runs)
    table = pooled["table"]
    with (out / "batch_runs.csv").open("w", newline="") as stream:
        keys = sorted({k for row in table for k in row}, key=lambda k: (k != "run", k))
        writer = csv.DictWriter(stream, fieldnames=keys)
        writer.writeheader()
        writer.writerows(table)
    numeric = {k for row in table for k, v in row.items() if isinstance(v, (int, float))}
    summary = dict(runs=[r["name"] for r in runs], excluded=sorted(args.exclude),
                   statistics={k: _stats([row[k] for row in table if k in row])
                               for k in sorted(numeric)})
    (out / "batch_summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    plot_coverage(out / "batch_coverage.png", pooled)
    plot_timing(out / "batch_timing.png", runs, pooled)
    print(json.dumps({k: summary["statistics"][k] for k in (
        "final_coverage_effectiveness", "final_locational_cost",
        "ground_station_core_utilization_percent")}, indent=2))


if __name__ == "__main__":
    main()
