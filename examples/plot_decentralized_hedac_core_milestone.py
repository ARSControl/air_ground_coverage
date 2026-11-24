"""Render deterministic local-history/local-heat decentralized HEDAC output."""

from __future__ import annotations

import argparse
from pathlib import Path
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np

if __package__ in {None, ""}:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from src.core.base import HEDACParams, MapLoader  # noqa: E402
from src.core.decentralized_hedac import DecentralizedHEDACAlgorithm  # noqa: E402
from src.models.agents import AgentTeam, DubinsAgent  # noqa: E402


DEFAULT_OUTPUT = Path("docs/assets/decentralized_hedac_core_milestone.png")


def render(output_path: str | Path = DEFAULT_OUTPUT) -> Path:
    size = 25
    grid_x, grid_y = np.meshgrid(np.arange(size), np.arange(size))
    target = np.exp(
        -((grid_x - 18.0) ** 2 + (grid_y - 7.0) ** 2) / 18.0
    ) + 0.7 * np.exp(-((grid_x - 9.0) ** 2 + (grid_y - 18.0) ** 2) / 12.0)
    target /= target.sum()
    params = HEDACParams.from_dict(
        {
            "simulation": {"num_agents": 3, "dt": 0.1},
            "heat_equation": {
                "alpha": 0.4,
                "source_strength": 1.0,
                "beta": 0.05,
                "local_cooling": 0.0,
                "cfl_safety": 0.9,
            },
            "agents": {
                "max_velocity": 1.0,
                "dt_agent": 0.1,
                "agent_radius": 1.5,
                "min_kernel_val": 0.01,
                "wall_avoidance_weight": 0.5,
            },
            "multi_agent": {"sensing_range": 5.0},
            "map": {"size": [size, size], "resolution": 1.0},
            "gpr": {"min_samples": 100},
            "visualization": {"gp_debug": False},
            "ergodic_control": {"neighbor_weighting": "hard"},
        }
    )
    starts = ((4.0, 4.0), (7.0, 5.0), (18.0, 18.0))
    headings = (0.1, 0.8, -2.4)
    agents = [
        DubinsAgent(
            np.asarray(position),
            heading,
            forward_speed=0.8,
            max_bank_angle=45.0,
            dt=0.1,
            agent_id=index,
            observations_range=2,
            observations_count=1,
            sens_range=5.0,
        )
        for index, (position, heading) in enumerate(zip(starts, headings, strict=True))
    ]
    team = AgentTeam(agents)
    controller = DecentralizedHEDACAlgorithm(
        params, MapLoader(size=(size, size), resolution=1.0), target
    )
    for step in range(80):
        controller.step(
            team,
            step,
            external_goal_density=target,
            update_legacy_gp=False,
        )

    figure, axes = plt.subplots(2, 2, figsize=(11.0, 9.0), constrained_layout=True)
    trajectory_axis = axes[0, 0]
    trajectory_axis.imshow(target, origin="lower", cmap="magma")
    colors = ("tab:blue", "tab:green", "tab:cyan")
    for index, (agent, color) in enumerate(zip(agents, colors, strict=True)):
        history = agent.x_hist
        trajectory_axis.plot(
            history[:, 0], history[:, 1], color=color, label=f"A{index}"
        )
        trajectory_axis.scatter(*history[0], color=color, marker="o", edgecolor="white")
        trajectory_axis.scatter(*history[-1], color=color, marker="x", s=55)
    for index, start in enumerate(starts):
        for neighbor in range(index + 1, len(starts)):
            end = starts[neighbor]
            if np.linalg.norm(np.asarray(start) - np.asarray(end)) <= 5.0:
                trajectory_axis.plot(
                    [start[0], end[0]],
                    [start[1], end[1]],
                    color="white",
                    linestyle=":",
                    linewidth=1.4,
                )
    for index, neighbors in enumerate(controller.neighbor_sets):
        for neighbor in neighbors:
            if neighbor <= index:
                continue
            start = agents[index].position
            end = agents[neighbor].position
            trajectory_axis.plot(
                [start[0], end[0]], [start[1], end[1]], "w--", linewidth=1.2
            )
    trajectory_axis.set_title("Target, trajectories, and initial/final range links")
    trajectory_axis.set_xlim(0, size - 1)
    trajectory_axis.set_ylim(0, size - 1)
    trajectory_axis.legend(loc="upper left")

    for index, axis in enumerate((axes[0, 1], axes[1, 0], axes[1, 1])):
        image = axis.imshow(
            controller.local_heat_fields[index], origin="lower", cmap="viridis"
        )
        axis.plot(
            agents[index].x_hist[:, 0],
            agents[index].x_hist[:, 1],
            color="white",
            linewidth=1.2,
        )
        axis.set_title(
            f"A{index} local heat; neighbors={controller.neighbor_sets[index]}"
        )
        figure.colorbar(image, ax=axis, shrink=0.82)
    destination = Path(output_path)
    destination.parent.mkdir(parents=True, exist_ok=True)
    figure.suptitle("Decentralized HEDAC: independent local histories and heat fields")
    figure.savefig(destination, dpi=180, facecolor="white")
    plt.close(figure)
    return destination


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=DEFAULT_OUTPUT)
    arguments = parser.parse_args()
    print(f"decentralized_hedac_core_plot={render(arguments.output)}")


if __name__ == "__main__":
    main()
