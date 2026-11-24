"""Plot deterministic common coverage metrics from the paired method evaluator."""

from __future__ import annotations

from pathlib import Path
import sys
import tempfile

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

if __package__ in {None, ""}:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from evaluation.comparison_io import (  # noqa: E402
    BASELINE_COMPARISON_EVALUATED_ARCHIVE_KIND,
    load_archive,
)
from evaluation.evaluate_baseline_comparison import (  # noqa: E402
    evaluate_baseline_comparison,
)
from evaluation.run_egerstedt_comparison import (  # noqa: E402
    run_egerstedt_comparison,
)
from evaluation.run_multifidelity_comparison import (  # noqa: E402
    run_multifidelity_comparison,
)


OUTPUT_PATH = Path("docs/assets/baseline_comparison_metrics_milestone.png")
COLORS = {"multifidelity": "#0072B2", "egerstedt": "#D55E00"}
LABELS = {
    "multifidelity": "Proposed multi-fidelity",
    "egerstedt": "Egerstedt baseline",
}


def main() -> None:
    with tempfile.TemporaryDirectory(prefix="baseline-metrics-") as directory:
        root = Path(directory)
        proposed_path = root / "multifidelity.npz"
        baseline_path = root / "egerstedt.npz"
        evaluated_path = root / "evaluated.npz"
        run_multifidelity_comparison(
            "configs/multifidelity_ablation_smoke.yaml",
            proposed_path,
            episodes=1,
            num_steps=8,
        )
        run_egerstedt_comparison(proposed_path, baseline_path)
        evaluate_baseline_comparison(
            proposed_path,
            baseline_path,
            evaluated_path,
        )
        metadata, values = load_archive(
            evaluated_path,
            expected_kind=BASELINE_COMPARISON_EVALUATED_ARCHIVE_KIND,
        )

    times = values["state_times"]
    methods = [str(value) for value in values["method_names"]]
    figure, axes = plt.subplots(1, 2, figsize=(11.2, 4.4), constrained_layout=True)
    for method_index, method in enumerate(methods):
        color = COLORS[method]
        label = LABELS[method]
        axes[0].plot(
            times,
            values["coverage"][method_index, 0],
            color=color,
            linewidth=2.4,
            marker="o",
            markersize=4,
            label=label,
        )
        axes[1].plot(
            times,
            values["covered_probability_mass"][method_index, 0],
            color=color,
            linewidth=2.4,
            marker="o",
            markersize=4,
            label=f"{label}: visible",
        )
        axes[1].axhline(
            values["coverage_oracle_mass"][method_index, 0],
            color=color,
            linewidth=1.8,
            linestyle="--",
            label=f"{label}: equal-area oracle",
        )

    axes[0].set_title("Common footprint-normalized coverage")
    axes[0].set_xlabel("Mission time [s]")
    axes[0].set_ylabel("Coverage effectiveness")
    axes[0].set_ylim(0.0, 1.02)
    axes[0].grid(alpha=0.25)
    axes[0].legend(fontsize=8)
    axes[1].set_title("Visible hidden-truth mass and oracle")
    axes[1].set_xlabel("Mission time [s]")
    axes[1].set_ylabel("Probability mass")
    axes[1].set_ylim(0.0, 1.02)
    axes[1].grid(alpha=0.25)
    axes[1].legend(fontsize=7)
    figure.suptitle(
        "Offline paired comparison metrics from real saved trajectories\n"
        f"scenario {metadata['scenario_fingerprint'][:12]}…, seed "
        f"{int(values['seeds'][0])}"
    )

    OUTPUT_PATH.parent.mkdir(parents=True, exist_ok=True)
    figure.savefig(OUTPUT_PATH, dpi=180, facecolor="white", bbox_inches="tight")
    plt.close(figure)
    print(f"baseline_metrics_plot={OUTPUT_PATH}")
    print(f"scenario_fingerprint={metadata['scenario_fingerprint']}")
    for method_index, method in enumerate(methods):
        print(
            f"{method}_final_coverage="
            f"{values['final_coverage'][method_index, 0]:.12g}"
        )
        print(
            f"{method}_time_average_coverage="
            f"{values['time_average_coverage'][method_index, 0]:.12g}"
        )
        print(
            f"{method}_oracle_mass="
            f"{values['coverage_oracle_mass'][method_index, 0]:.12g}"
        )


if __name__ == "__main__":
    main()
