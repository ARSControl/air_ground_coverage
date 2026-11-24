"""Generate the deterministic footprint-normalized coverage milestone figure."""

from __future__ import annotations

from pathlib import Path
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import Wedge  # noqa: E402
import numpy as np

if __package__ in {None, ""}:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from evaluation.multifidelity_metrics import (  # noqa: E402
    covered_probability_mass,
    footprint_normalized_coverage,
    maximum_density_mass_for_area,
    normalized_density,
    sector_footprint_area,
)


OUTPUT_PATH = Path("docs/assets/coverage_metric_milestone.png")


def main() -> None:
    axis = np.linspace(0.0, 10.0, 101)
    grid_x, grid_y = np.meshgrid(axis, axis)
    points = np.column_stack((grid_x.ravel(), grid_y.ravel()))
    cell_area = float((axis[1] - axis[0]) ** 2)
    weights = np.full(points.shape[0], cell_area)
    unnormalized = (
        1.2 * np.exp(-0.5 * ((grid_x - 3.6) ** 2 + (grid_y - 4.2) ** 2))
        + 0.9
        * np.exp(
            -0.5 * (((grid_x - 7.6) / 1.2) ** 2 + ((grid_y - 7.1) / 0.8) ** 2)
        )
        + 0.03
    )
    density = normalized_density(unnormalized.ravel(), weights)
    states = np.array([[2.3, 4.2, 0.0], [6.3, 7.1, 0.0]])
    fov_degrees = 90.0
    sensing_range = 2.0
    area_budget = states.shape[0] * sector_footprint_area(
        fov_degrees=fov_degrees, sensing_range=sensing_range
    )
    oracle_mass = maximum_density_mass_for_area(
        density, weights, area_budget=area_budget
    )
    visible_mass = covered_probability_mass(
        points,
        density,
        weights,
        states,
        fov_degrees=fov_degrees,
        sensing_range=sensing_range,
    )
    effectiveness = footprint_normalized_coverage(visible_mass, oracle_mass)

    figure, axes = plt.subplots(1, 2, figsize=(10.5, 4.2), constrained_layout=True)
    image = axes[0].imshow(
        density.reshape(grid_x.shape),
        origin="lower",
        extent=(0.0, 10.0, 0.0, 10.0),
        cmap="magma",
        aspect="equal",
    )
    for state in states:
        heading = np.rad2deg(state[2])
        axes[0].add_patch(
            Wedge(
                state[:2],
                sensing_range,
                heading - 0.5 * fov_degrees,
                heading + 0.5 * fov_degrees,
                facecolor="#00e5ff",
                edgecolor="white",
                linewidth=1.5,
                alpha=0.28,
            )
        )
        axes[0].plot(*state[:2], "o", color="#00e5ff", markeredgecolor="white")
    axes[0].set_title("Truth density and actual sensing sectors")
    axes[0].set_xlabel("x")
    axes[0].set_ylabel("y")
    figure.colorbar(image, ax=axes[0], label="Probability density")

    bars = axes[1].bar(
        ["Actually visible", "Densest-area oracle"],
        [visible_mass, oracle_mass],
        color=["#0072B2", "#D55E00"],
    )
    axes[1].bar_label(bars, fmt="%.3f", padding=3)
    axes[1].set_ylim(0.0, min(1.0, 1.2 * oracle_mass))
    axes[1].set_ylabel("Ground-truth probability mass")
    axes[1].set_title(
        "Footprint-normalized effectiveness\n"
        rf"$E_{{\rm cov}}={visible_mass:.3f}/{oracle_mass:.3f}={effectiveness:.3f}$"
    )
    axes[1].grid(axis="y", alpha=0.25)
    figure.suptitle(
        "Fixed area budget = "
        f"{area_budget:.2f} ({100.0 * area_budget / np.sum(weights):.1f}% of grid area)"
    )

    OUTPUT_PATH.parent.mkdir(parents=True, exist_ok=True)
    figure.savefig(OUTPUT_PATH, dpi=180, facecolor="white", bbox_inches="tight")
    plt.close(figure)
    print(f"coverage_metric_plot={OUTPUT_PATH}")
    print(f"visible_mass={visible_mass:.12g}")
    print(f"oracle_mass={oracle_mass:.12g}")
    print(f"coverage_effectiveness={effectiveness:.12g}")


if __name__ == "__main__":
    main()
