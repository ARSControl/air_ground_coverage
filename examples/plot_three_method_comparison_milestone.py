"""Generate deterministic full-mission three-method comparison figures."""

from __future__ import annotations

from pathlib import Path
import tempfile

from evaluation.comparison_io import (
    THREE_METHOD_COMPARISON_EVALUATED_ARCHIVE_KIND,
    ZHANG_COMPARISON_RAW_ARCHIVE_KIND,
    load_archive,
)
from evaluation.plot_three_method_comparison import plot_three_method_comparison
from evaluation.run_baseline_comparison_pipeline import (
    run_baseline_comparison_pipeline,
)


OUTPUT_DIRECTORY = Path("docs/assets/three_method_comparison_milestone")


def main() -> None:
    with tempfile.TemporaryDirectory(prefix="three-method-comparison-") as directory:
        result = run_baseline_comparison_pipeline(
            "configs/baseline_comparison_a3_g7.yaml",
            "configs/zhang_comparison.yaml",
            Path(directory),
            episodes=1,
            num_steps=300,
            bootstrap_samples=100,
            episode=0,
            progress=False,
        )
        metrics, trajectories = plot_three_method_comparison(
            result.evaluated,
            result.multifidelity_raw,
            result.egerstedt_raw,
            result.zhang_raw,
            OUTPUT_DIRECTORY,
            episode=0,
            dpi=180,
        )
        _, evaluated = load_archive(
            result.evaluated,
            expected_kind=THREE_METHOD_COMPARISON_EVALUATED_ARCHIVE_KIND,
        )
        _, zhang = load_archive(
            result.zhang_raw,
            expected_kind=ZHANG_COMPARISON_RAW_ARCHIVE_KIND,
        )
        final_coverage = evaluated["final_coverage"][:, 0].tolist()
        time_average_coverage = evaluated["time_average_coverage"][:, 0].tolist()
        final_cost = evaluated["final_locational_cost"][:, 0].tolist()
        ground_travel = evaluated["ground_travel_distance"][:, 0, -1].tolist()
        transition_time = float(zhang["phase_transition_time"][0])
    print(f"three_method_metrics_milestone={metrics}")
    print(f"three_method_trajectories_milestone={trajectories}")
    print(f"final_coverage={final_coverage}")
    print(f"time_average_coverage={time_average_coverage}")
    print(f"final_locational_cost={final_cost}")
    print(f"ground_travel={ground_travel}")
    print(f"zhang_phase_transition_time={transition_time}")


if __name__ == "__main__":
    main()
