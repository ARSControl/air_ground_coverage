"""Publication PDFs of a pooled SITL batch: one figure per file, no titles.

Fonts are embedded as TrueType (Type 42) through
``evaluation.publication_fonts``, so the PDFs contain no Type 3 fonts.
Writes, into ``--output-dir``:

* ``laptop_update_components.pdf``: mean update duration stacked by component;
* ``laptop_update_per_run.pdf``: total update duration per run, mean ± std;
* ``ground_robot_cycles.pdf`` / ``aerial_robot_cycles.pdf``: per-cycle loop
  durations, median and 5-95 % band in 5 s bins;
* ``locational_cost.pdf`` / ``coverage_effectiveness.pdf``.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np

from evaluation.publication_fonts import configure_publication_fonts
from evaluation.sitl_batch_analysis import STATION_COLORS
from evaluation.sitl_batch_summary import binned_quantiles, load_runs, summarize, update_series

COMPONENTS = (
    ("Retention filter", ("retention_filter",), STATION_COLORS[2]),
    ("MFGP fit", ("gp_fit",), STATION_COLORS[3]),
    ("Posterior prediction", ("posterior",), STATION_COLORS[4]),
    ("Data exchange", ("publish",), STATION_COLORS[5]),
    ("Other", ("other",), STATION_COLORS[7]),
)
LOOPS = (
    ("planner", "Planner", "#d95f02"),
    ("command", "Command + CBF", "#e6ab02"),
    ("target_input", "Target input", "#7570b3"),
    ("peer_pose", "Peer poses", "#66a61e"),
    ("sampling", "Sampling", "#386cb0"),
)
STYLE = {
    "font.size": 10,
    "axes.labelsize": 10,
    "xtick.labelsize": 9,
    "ytick.labelsize": 9,
    "legend.fontsize": 8,
    "axes.linewidth": 0.8,
    "lines.linewidth": 1.4,
}
SIZE = (3.5, 2.5)  # one IEEE column
COMPONENTS_SIZE = (3.5, 2.0)  # same column width, wider aspect for the component stack


def _figure(plt, size=SIZE):
    fig, ax = plt.subplots(figsize=size, layout="constrained")
    ax.grid(alpha=0.25, which="both", linewidth=0.5)
    return fig, ax


def write_pdfs(runs, pooled, out):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    configure_publication_fonts()
    plt.rcParams.update(STYLE)
    out.mkdir(parents=True, exist_ok=True)
    written = []
    duration = float(pooled["time"][-1])
    grid = np.arange(0.0, duration + 1e-9, 1.0)
    series = [s for s in (update_series(r["rows"], grid) for r in runs) if s is not None]

    fig, ax = _figure(plt, COMPONENTS_SIZE)
    means = [np.mean([sum(s[k] for k in keys) for s in series], axis=0)
             for _, keys, _ in COMPONENTS]
    ax.stackplot(grid, *means, labels=[l for l, _, _ in COMPONENTS],
                 colors=[c for _, _, c in COMPONENTS], alpha=0.9, linewidth=0)
    ax.plot(grid, np.mean([s["total"] for s in series], axis=0), color="black", lw=0.9,
            label="Total")
    handles, labels = ax.get_legend_handles_labels()
    # Above the axes: with a long plateau the stack fills the plot area.
    ax.legend(handles[::-1], labels[::-1], loc="lower center", bbox_to_anchor=(0.5, 1.0),
              ncol=3, frameon=False, columnspacing=0.8, handlelength=1.4, borderaxespad=0.1,
              labelspacing=0.25, handletextpad=0.4)
    ax.set(xlabel="Mission time (s)", ylabel="Duration (ms)", xlim=(0, duration),
           ylim=(0, None))
    written.append(out / "laptop_update_components.pdf")
    fig.savefig(written[-1])
    plt.close(fig)

    fig, ax = _figure(plt)
    totals = np.stack([s["total"] for s in series])
    for row in totals:
        ax.plot(grid, row, color="#d95f02", alpha=0.18, lw=0.6)
    mean, std = totals.mean(axis=0), totals.std(axis=0)
    ax.fill_between(grid, np.maximum(mean - std, 0), mean + std, color="#d95f02", alpha=0.25,
                    lw=0, label="Mean ± 1 std")
    ax.plot(grid, mean, color="#d95f02", lw=1.6, label="Mean")
    ax.plot([], [], color="#d95f02", alpha=0.4, lw=0.6, label="Individual runs")
    ax.legend(loc="upper left", frameon=False)
    ax.set(xlabel="Mission time (s)", ylabel="Update duration (ms)", xlim=(0, duration),
           ylim=(0, None))
    written.append(out / "laptop_update_per_run.pdf")
    fig.savefig(written[-1])
    plt.close(fig)

    manifest = runs[0]["manifest"]
    edges = np.arange(0.0, duration + 5.0, 5.0)
    centers = 0.5 * (edges[:-1] + edges[1:])
    rows = [r for run in runs for r in run["rows"]]
    for role, name in (("ground", "ground_robot_cycles.pdf"), ("aerial", "aerial_robot_cycles.pdf")):
        vehicles = [v["id"] for v in manifest["vehicles"] if v["role"] == role]
        fig, ax = _figure(plt)
        for loop, label, color in LOOPS:
            q = binned_quantiles(rows, vehicles, loop, edges)
            if np.all(np.isnan(q)):
                continue
            ax.fill_between(centers, q[1], q[2], color=color, alpha=0.2, lw=0)
            ax.plot(centers, q[0], color=color, label=label)
        ax.set(xlabel="Mission time (s)", ylabel="Cycle duration (ms)", yscale="log",
               xlim=(0, duration))
        # Legend above the axes so it never covers curves or tick labels.
        ax.legend(loc="lower center", bbox_to_anchor=(0.5, 1.0), ncol=3, frameon=False,
                  columnspacing=0.8, handlelength=1.4, borderaxespad=0.2)
        written.append(out / name)
        fig.savefig(written[-1])
        plt.close(fig)

    for key, ylabel, color, name, ylim in (
        ("cost", "Locational cost (m$^2$)", "#d95f02", "locational_cost.pdf", (0, None)),
        ("coverage", "Coverage effectiveness", "#1b9e77", "coverage_effectiveness.pdf", (0, 1)),
    ):
        fig, ax = _figure(plt)
        values = pooled[key]
        for row in values:
            ax.plot(pooled["time"], row, color=color, alpha=0.15, lw=0.5)
        mean, std = values.mean(axis=0), values.std(axis=0)
        ax.fill_between(pooled["time"], np.maximum(mean - std, 0), mean + std, color=color,
                        alpha=0.25, lw=0, label="Mean ± 1 std")
        ax.plot(pooled["time"], mean, color=color, lw=1.6, label=f"Mean (n={len(values)})")
        ax.legend(loc="upper right", frameon=False)
        ax.set(xlabel="Mission time (s)", ylabel=ylabel, xlim=(0, duration), ylim=ylim)
        written.append(out / name)
        fig.savefig(written[-1])
        plt.close(fig)
    return written


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("batch_dir", type=Path)
    parser.add_argument("--exclude", nargs="*", default=[])
    parser.add_argument("--output-dir", type=Path, required=True)
    args = parser.parse_args(argv)
    runs = load_runs(args.batch_dir, set(args.exclude))
    pooled = summarize(runs)
    written = write_pdfs(runs, pooled, args.output_dir)
    for path in written:
        if b"/Subtype /Type3" in path.read_bytes():
            raise RuntimeError(f"Type 3 font found in {path}")
    (args.output_dir / "publication_figures.json").write_text(json.dumps(dict(
        runs=[r["name"] for r in runs], excluded=sorted(args.exclude),
        files=[p.name for p in written]), indent=2) + "\n")
    print("\n".join(str(p) for p in written))


if __name__ == "__main__":
    main()
