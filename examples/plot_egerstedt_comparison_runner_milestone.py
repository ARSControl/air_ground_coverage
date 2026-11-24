"""Generate a deterministic visual of the paired Egerstedt runner."""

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
    EGERSTEDT_COMPARISON_RAW_ARCHIVE_KIND,
    MULTIFIDELITY_COMPARISON_RAW_ARCHIVE_KIND,
    load_archive,
)
from evaluation.run_egerstedt_comparison import (  # noqa: E402
    run_egerstedt_comparison,
)
from evaluation.run_multifidelity_comparison import (  # noqa: E402
    run_multifidelity_comparison,
)


OUTPUT_PATH = Path("docs/assets/egerstedt_comparison_runner_milestone.png")


def main() -> None:
    with tempfile.TemporaryDirectory(prefix="egerstedt-runner-") as directory:
        proposed_path = Path(directory) / "multifidelity" / "raw.npz"
        baseline_path = Path(directory) / "egerstedt" / "raw.npz"
        run_multifidelity_comparison(
            "configs/multifidelity_ablation_smoke.yaml",
            proposed_path,
            episodes=1,
            num_steps=8,
        )
        run_egerstedt_comparison(proposed_path, baseline_path)
        proposed_metadata, proposed = load_archive(
            proposed_path,
            expected_kind=MULTIFIDELITY_COMPARISON_RAW_ARCHIVE_KIND,
        )
        baseline_metadata, baseline = load_archive(
            baseline_path,
            expected_kind=EGERSTEDT_COMPARISON_RAW_ARCHIVE_KIND,
        )

    truth = proposed["truth_field_grid"][0]
    height, width = truth.shape
    figure, axes = plt.subplots(1, 2, figsize=(10.5, 4.5), constrained_layout=True)
    trajectories = (
        (
            axes[0],
            proposed["aerial_states"][0, :, :, :2],
            proposed["ground_states"][0, :, :, :2],
            "Proposed multi-fidelity method",
        ),
        (
            axes[1],
            baseline["aerial_positions"][0],
            baseline["ground_positions"][0],
            "Egerstedt baseline",
        ),
    )
    for axis, aerial, ground, title in trajectories:
        image = axis.imshow(
            truth,
            origin="lower",
            extent=(0.0, width - 1.0, 0.0, height - 1.0),
            cmap="magma",
            aspect="equal",
        )
        for robot in range(aerial.shape[1]):
            axis.plot(
                aerial[:, robot, 0],
                aerial[:, robot, 1],
                "--",
                color="#2563eb",
                linewidth=2.0,
                label="Aerial" if robot == 0 else None,
            )
            axis.scatter(
                aerial[0, robot, 0],
                aerial[0, robot, 1],
                marker="x",
                s=65,
                color="white",
            )
            axis.scatter(
                aerial[-1, robot, 0],
                aerial[-1, robot, 1],
                marker="^",
                s=70,
                color="#2563eb",
                edgecolor="white",
            )
        for robot in range(ground.shape[1]):
            axis.plot(
                ground[:, robot, 0],
                ground[:, robot, 1],
                color="#00e5ff",
                linewidth=2.5,
                label="Ground" if robot == 0 else None,
            )
            axis.scatter(
                ground[0, robot, 0],
                ground[0, robot, 1],
                marker="x",
                s=65,
                color="white",
            )
            axis.scatter(
                ground[-1, robot, 0],
                ground[-1, robot, 1],
                marker="o",
                s=60,
                color="#00e5ff",
                edgecolor="white",
            )
        axis.set_xlim(-0.4, width - 0.6)
        axis.set_ylim(-0.4, height - 0.6)
        axis.set_xlabel("x")
        axis.set_ylabel("y")
        axis.set_title(title)
        axis.legend(loc="lower left", fontsize=8)

    figure.colorbar(image, ax=axes, label="Shared hidden HIGH-fidelity truth")
    figure.suptitle(
        "Separate algorithms, identical saved scenario\n"
        f"fingerprint {proposed_metadata['scenario_fingerprint'][:12]}…"
    )
    assert (
        proposed_metadata["scenario_fingerprint"]
        == baseline_metadata["scenario_fingerprint"]
    )
    OUTPUT_PATH.parent.mkdir(parents=True, exist_ok=True)
    figure.savefig(OUTPUT_PATH, dpi=180, facecolor="white", bbox_inches="tight")
    plt.close(figure)
    print(f"egerstedt_runner_plot={OUTPUT_PATH}")
    print(f"scenario_fingerprint={proposed_metadata['scenario_fingerprint']}")
    print(f"final_locational_cost={baseline['locational_cost'][0, -1]:.12g}")


if __name__ == "__main__":
    main()
