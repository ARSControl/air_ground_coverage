"""Generate a deterministic visual of the baseline-comparison archive contract."""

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
    MULTIFIDELITY_COMPARISON_RAW_ARCHIVE_KIND,
    load_archive,
)
from evaluation.run_multifidelity_comparison import (  # noqa: E402
    run_multifidelity_comparison,
)


OUTPUT_PATH = Path("docs/assets/multifidelity_comparison_runner_milestone.png")


def main() -> None:
    with tempfile.TemporaryDirectory(prefix="comparison-runner-") as directory:
        archive_path = Path(directory) / "raw.npz"
        run_multifidelity_comparison(
            "configs/multifidelity_ablation_smoke.yaml",
            archive_path,
            episodes=1,
            num_steps=4,
        )
        metadata, values = load_archive(
            archive_path,
            expected_kind=MULTIFIDELITY_COMPARISON_RAW_ARCHIVE_KIND,
        )

    truth = values["truth_field_grid"][0]
    aerial = values["aerial_states"][0]
    ground = values["ground_states"][0]
    height, width = truth.shape
    figure, axes = plt.subplots(1, 2, figsize=(10.5, 4.5), constrained_layout=True)

    for axis in axes:
        image = axis.imshow(
            truth,
            origin="lower",
            extent=(0.0, width - 1.0, 0.0, height - 1.0),
            cmap="magma",
            aspect="equal",
        )
        axis.set_xlabel("x")
        axis.set_ylabel("y")
        axis.set_xlim(-0.4, width - 0.6)
        axis.set_ylim(-0.4, height - 0.6)

    axes[0].scatter(
        aerial[0, :, 0],
        aerial[0, :, 1],
        marker="^",
        s=75,
        color="#2563eb",
        edgecolor="white",
        label="Aerial initial state",
    )
    axes[0].scatter(
        ground[0, :, 0],
        ground[0, :, 1],
        marker="o",
        s=65,
        color="#00e5ff",
        edgecolor="white",
        label="Ground initial state",
    )
    axes[0].set_title("Saved scenario inputs\ntruth, map, and initial states")
    axes[0].legend(loc="lower left", fontsize=8)

    for robot in range(aerial.shape[1]):
        axes[1].plot(
            aerial[:, robot, 0],
            aerial[:, robot, 1],
            "--",
            color="#2563eb",
            linewidth=2.0,
        )
        axes[1].scatter(
            aerial[-1, robot, 0],
            aerial[-1, robot, 1],
            marker="^",
            s=75,
            color="#2563eb",
            edgecolor="white",
        )
    for robot in range(ground.shape[1]):
        axes[1].plot(
            ground[:, robot, 0],
            ground[:, robot, 1],
            color="#00e5ff",
            linewidth=2.5,
        )
        axes[1].scatter(
            ground[-1, robot, 0],
            ground[-1, robot, 1],
            marker="o",
            s=65,
            color="#00e5ff",
            edgecolor="white",
        )
    axes[1].set_title(
        "Proposed method outputs\ntrajectories, posteriors, and phase timing"
    )
    figure.colorbar(image, ax=axes, label="Hidden HIGH-fidelity truth")
    figure.suptitle(
        "Replayable comparison archive — "
        f"seed {int(values['seeds'][0])}, {metadata['num_steps']} steps"
    )

    OUTPUT_PATH.parent.mkdir(parents=True, exist_ok=True)
    figure.savefig(OUTPUT_PATH, dpi=180, facecolor="white", bbox_inches="tight")
    plt.close(figure)
    print(f"comparison_runner_plot={OUTPUT_PATH}")
    print(f"posterior_records={values['posterior_time'].size}")
    print(f"saved_state_count={values['state_times'].size}")


if __name__ == "__main__":
    main()
