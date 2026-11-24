"""Generate deterministic separate trajectory plots from paired raw archives."""

from __future__ import annotations

from pathlib import Path
import sys
import tempfile

if __package__ in {None, ""}:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from evaluation.plot_baseline_comparison import (  # noqa: E402
    plot_baseline_comparison,
)
from evaluation.run_egerstedt_comparison import (  # noqa: E402
    run_egerstedt_comparison,
)
from evaluation.run_multifidelity_comparison import (  # noqa: E402
    run_multifidelity_comparison,
)


OUTPUT_ROOT = Path("docs/assets/comparison_trajectory_milestone")


def main() -> None:
    with tempfile.TemporaryDirectory(prefix="separate-trajectory-plots-") as directory:
        multifidelity_path = Path(directory) / "multifidelity" / "raw.npz"
        egerstedt_path = Path(directory) / "egerstedt" / "raw.npz"
        run_multifidelity_comparison(
            "configs/multifidelity_ablation_smoke.yaml",
            multifidelity_path,
            episodes=1,
            num_steps=8,
        )
        run_egerstedt_comparison(multifidelity_path, egerstedt_path)
        multifidelity_plot, egerstedt_plot = plot_baseline_comparison(
            multifidelity_path,
            egerstedt_path,
            output_root=OUTPUT_ROOT,
            episode=0,
        )
    print(f"multifidelity_trajectory_plot={multifidelity_plot}")
    print(f"egerstedt_trajectory_plot={egerstedt_plot}")


if __name__ == "__main__":
    main()
