"""Generate the deterministic automatic baseline metric-plot milestone."""

from __future__ import annotations

from pathlib import Path
import sys
import tempfile

if __package__ in {None, ""}:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from evaluation.comparison_io import (  # noqa: E402
    BASELINE_COMPARISON_EVALUATED_ARCHIVE_KIND,
    load_archive,
)
from evaluation.evaluate_baseline_comparison import (  # noqa: E402
    evaluate_baseline_comparison,
)
from evaluation.plot_baseline_comparison_metrics import (  # noqa: E402
    plot_baseline_comparison_metrics,
)
from evaluation.run_egerstedt_comparison import (  # noqa: E402
    run_egerstedt_comparison,
)
from evaluation.run_multifidelity_comparison import (  # noqa: E402
    run_multifidelity_comparison,
)


OUTPUT_PATH = Path("docs/assets/baseline_comparison_output_plot_milestone.png")


def main() -> None:
    with tempfile.TemporaryDirectory(prefix="baseline-output-plot-") as directory:
        root = Path(directory)
        proposed_path = root / "multifidelity" / "raw.npz"
        baseline_path = root / "egerstedt" / "raw.npz"
        evaluated_path = root / "evaluated.npz"
        run_multifidelity_comparison(
            "configs/multifidelity_ablation_smoke.yaml",
            proposed_path,
            episodes=1,
            num_steps=8,
        )
        run_egerstedt_comparison(proposed_path, baseline_path)
        evaluate_baseline_comparison(proposed_path, baseline_path, evaluated_path)
        metadata, values = load_archive(
            evaluated_path,
            expected_kind=BASELINE_COMPARISON_EVALUATED_ARCHIVE_KIND,
        )
        plot_baseline_comparison_metrics(evaluated_path, OUTPUT_PATH)

    print(f"baseline_metrics_plot={OUTPUT_PATH}")
    print(f"scenario_fingerprint={metadata['scenario_fingerprint']}")
    for method_index, method in enumerate(values["method_names"]):
        print(
            f"{method}_final_coverage="
            f"{values['final_coverage'][method_index, 0]:.12g}"
        )
        print(
            f"{method}_time_average_coverage="
            f"{values['time_average_coverage'][method_index, 0]:.12g}"
        )


if __name__ == "__main__":
    main()
