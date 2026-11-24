"""Generate deterministic real-output figures for the Zhang-LR milestone."""

from __future__ import annotations

from pathlib import Path
import tempfile

import numpy as np

from evaluation.comparison_io import (
    THREE_METHOD_COMPARISON_EVALUATED_ARCHIVE_KIND,
    load_archive,
)
from evaluation.plot_three_method_comparison import plot_three_method_comparison
from evaluation.run_baseline_comparison_pipeline import (
    run_baseline_comparison_pipeline,
)


OUTPUT_DIRECTORY = Path("docs/assets/zhang_lr_milestone")


def main() -> None:
    with tempfile.TemporaryDirectory(prefix="zhang-lr-") as directory:
        result = run_baseline_comparison_pipeline(
            "configs/baseline_comparison_a3_g7.yaml",
            "configs/zhang_lr_comparison.yaml",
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
        metadata, evaluated = load_archive(
            result.evaluated,
            expected_kind=THREE_METHOD_COMPARISON_EVALUATED_ARCHIVE_KIND,
        )
        support = evaluated["zhang_aerial_cell_support_fraction"]
        transition = float(evaluated["zhang_phase_transition_time"][0])
        final_coverage = float(evaluated["final_coverage"][2, 0])

    print(f"zhang_lr_metrics_milestone={metrics}")
    print(f"zhang_lr_trajectories_milestone={trajectories}")
    print(f"zhang_variant={metadata['zhang_variant']}")
    print(f"minimum_cell_support={float(np.min(support))}")
    print(f"final_mean_cell_support={float(np.mean(support[0, -1]))}")
    print(f"zhang_phase_transition_time={transition}")
    print(f"zhang_lr_final_coverage={final_coverage}")


if __name__ == "__main__":
    main()
