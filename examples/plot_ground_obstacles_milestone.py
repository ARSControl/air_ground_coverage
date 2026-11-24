"""Render the deterministic circular-ground-obstacle milestone artifact."""

from __future__ import annotations

from copy import deepcopy
from pathlib import Path
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import Circle  # noqa: E402
import numpy as np

if __package__ in {None, ""}:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from src.core.base import HEDACParams  # noqa: E402
from src.coupled_config import load_coupled_configuration  # noqa: E402
from src.coupled_simulation import build_coupled_simulation  # noqa: E402


OUTPUT_PATH = Path("docs/assets/circular_ground_obstacles_milestone.png")
SEED = 42
STEPS = 40


def main() -> None:
    configuration = load_coupled_configuration("configs/multifidelity_composition.yaml")
    aerial_values = deepcopy(configuration.aerial.to_dict())
    ground_values = deepcopy(configuration.ground.to_dict())
    # This mixed team is illustrative only; it does not select a composition
    # for the later estimator ablation or claim that A2/G6 is optimal.
    aerial_values["simulation"]["num_agents"] = 2
    ground_values["simulation"]["num_agents"] = 6
    simulation = build_coupled_simulation(
        HEDACParams.from_dict(aerial_values),
        HEDACParams.from_dict(ground_values),
        seed=SEED,
    )
    simulation.run(STEPS)
    snapshot = simulation.latest_posterior
    if snapshot is None or simulation.coordinator is None:
        raise RuntimeError("milestone simulation did not publish a posterior")

    figure, axes = plt.subplots(2, 2, figsize=(11.6, 9.3), constrained_layout=True)
    height, width = simulation.ground_map.shape
    extent = (0.0, float(width - 1), 0.0, float(height - 1))

    axes[0, 0].imshow(
        simulation.hedac.map,
        origin="lower",
        extent=extent,
        cmap="Blues",
        vmin=0,
        vmax=1,
        alpha=0.16,
    )
    _draw_obstacles(axes[0, 0], simulation, fill=False, linestyle="--")
    _draw_trajectories(
        axes[0, 0],
        simulation.aerial_team.get_histories(),
        color="#1479B8",
        label="aerial",
    )
    axes[0, 0].set_title("A. Aerial motion map (circles permit overflight)")

    axes[0, 1].imshow(
        simulation.ground_map,
        origin="lower",
        extent=extent,
        cmap="Greys",
        vmin=0,
        vmax=1,
        alpha=0.60,
    )
    _draw_obstacles(axes[0, 1], simulation, fill=False, linestyle="-")
    _draw_trajectories(
        axes[0, 1],
        simulation.ground_team.get_histories(),
        color="#D95F02",
        label="ground",
    )
    axes[0, 1].set_title("B. Ground occupancy and collision-free trajectories")

    high_image = axes[1, 0].imshow(
        simulation.coordinator.fields.high,
        origin="lower",
        extent=extent,
        cmap="viridis",
        aspect="equal",
    )
    _draw_obstacles(axes[1, 0], simulation, fill=False, linestyle="-")
    axes[1, 0].set_title("C. Masked hidden HIGH-fidelity field")
    figure.colorbar(high_image, ax=axes[1, 0], shrink=0.82)

    posterior_density = np.asarray(snapshot.density).reshape(snapshot.query_shape)
    density_image = axes[1, 1].imshow(
        posterior_density,
        origin="lower",
        extent=extent,
        cmap="magma",
        aspect="equal",
    )
    _draw_obstacles(axes[1, 1], simulation, fill=False, linestyle="-")
    axes[1, 1].set_title(f"D. Posterior target density (version {snapshot.version})")
    figure.colorbar(density_image, ax=axes[1, 1], shrink=0.82)

    for axis in axes.ravel():
        axis.set_xlim(extent[0], extent[1])
        axis.set_ylim(extent[2], extent[3])
        axis.set_xlabel("x [map units]")
        axis.set_ylabel("y [map units]")
        axis.set_aspect("equal")

    figure.suptitle(
        "Deterministic ground-only circular obstacles from production outputs\n"
        f"seed={SEED}, A2/G6 validation team, "
        f"count={len(simulation.ground_obstacle_centers)}, "
        f"radius={simulation.ground_obstacle_radius:g}",
        fontsize=14,
    )
    OUTPUT_PATH.parent.mkdir(parents=True, exist_ok=True)
    figure.savefig(OUTPUT_PATH, dpi=180, facecolor="white", bbox_inches="tight")
    plt.close(figure)

    obstacle_queries = _obstacle_query_mask(
        simulation.ground_map, snapshot.query_points
    )
    ground_collisions = sum(
        not _is_free(simulation.ground_map, position)
        for history in simulation.ground_team.get_histories()
        for position in history
    )
    print(f"artifact={OUTPUT_PATH}")
    print(f"occupied_cells={int(np.sum(simulation.ground_map))}")
    print(f"ground_collision_states={ground_collisions}")
    print(f"posterior_version={snapshot.version}")
    print(
        "maximum_obstacle_density="
        f"{float(np.max(snapshot.density[obstacle_queries])):.12g}"
    )


def _draw_obstacles(axis, simulation, *, fill: bool, linestyle: str) -> None:
    for center in simulation.ground_obstacle_centers:
        axis.add_patch(
            Circle(
                center,
                simulation.ground_obstacle_radius,
                fill=fill,
                facecolor="#303030" if fill else "none",
                edgecolor="#202020",
                linewidth=1.5,
                linestyle=linestyle,
            )
        )


def _draw_trajectories(axis, histories, *, color: str, label: str) -> None:
    for index, history in enumerate(histories):
        trajectory = np.asarray(history, dtype=float)
        axis.plot(
            trajectory[:, 0],
            trajectory[:, 1],
            color=color,
            linewidth=1.8,
            alpha=0.88,
            label=label if index == 0 else None,
        )
        axis.scatter(trajectory[0, 0], trajectory[0, 1], color=color, marker="o", s=25)
        axis.scatter(
            trajectory[-1, 0], trajectory[-1, 1], color=color, marker="x", s=35
        )
    axis.legend(frameon=False, loc="upper right")


def _obstacle_query_mask(occupancy: np.ndarray, query_points: np.ndarray) -> np.ndarray:
    x_indices = np.clip(
        np.rint(query_points[:, 0]).astype(int), 0, occupancy.shape[1] - 1
    )
    y_indices = np.clip(
        np.rint(query_points[:, 1]).astype(int), 0, occupancy.shape[0] - 1
    )
    return occupancy[y_indices, x_indices] == 1


def _is_free(occupancy: np.ndarray, position: np.ndarray) -> bool:
    x_index = int(np.clip(np.rint(position[0]), 0, occupancy.shape[1] - 1))
    y_index = int(np.clip(np.rint(position[1]), 0, occupancy.shape[0] - 1))
    return bool(occupancy[y_index, x_index] == 0)


if __name__ == "__main__":
    main()
