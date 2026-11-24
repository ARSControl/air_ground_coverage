"""Generate the deterministic real-output Zhang baseline milestone figure."""

from __future__ import annotations

from pathlib import Path
import tempfile

from evaluation.plot_zhang_baseline import plot_zhang_baseline
from evaluation.run_zhang_baseline import run_zhang_baseline


OUTPUT_PATH = Path("docs/assets/zhang_baseline_milestone.png")


def main() -> None:
    with tempfile.TemporaryDirectory(prefix="zhang-baseline-") as directory:
        archive = Path(directory) / "raw.npz"
        run_zhang_baseline(
            "configs/zhang_baseline_smoke.yaml",
            archive,
            num_steps=80,
        )
        plot_zhang_baseline(
            archive,
            OUTPUT_PATH,
            condition="A2/G5-R0.35",
            episode=0,
            dpi=180,
        )
    print(f"zhang_baseline_milestone={OUTPUT_PATH}")


if __name__ == "__main__":
    main()
