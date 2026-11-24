"""Render the deterministic obstacle-aware sampling milestone."""

from __future__ import annotations

import argparse
from dataclasses import dataclass
from pathlib import Path
import sys

import matplotlib.pyplot as plt
from matplotlib.patches import Circle
import numpy as np

if __package__ in {None, ""}:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from src.core.observations import Fidelity  # noqa: E402
from src.core.obstacles import line_of_sight_is_clear  # noqa: E402
from src.models.sensors import SimulatedScalarFieldSensor  # noqa: E402


@dataclass
class _Agent:
    id: int
    position: np.ndarray
    theta: float


@dataclass
class _Team:
    agents: list[_Agent]


def render_line_of_sight_sampling(output: str | Path) -> Path:
    """Plot fixed LOS probes and samples returned by the production sensor."""
    output_path = Path(output)
    occupancy = np.zeros((21, 25), dtype=np.int32)
    occupancy[4:17, 12] = 1
    occupancy[4, 12:18] = 1
    center = np.array([5.0, 10.0])
    sensing_range = 11.0
    probes = np.array(
        (
            (8.0, 4.0),
            (10.0, 9.0),
            (9.0, 15.0),
            (12.0, 10.0),
            (15.0, 7.0),
            (17.0, 4.0),
            (15.0, 16.0),
        ),
        dtype=float,
    )
    visible = np.array(
        [line_of_sight_is_clear(occupancy, center, point) for point in probes]
    )

    sensor = SimulatedScalarFieldSensor(
        Fidelity.HIGH,
        sample_count=36,
        sample_range=sensing_range,
        fov_degrees=360.0,
        noise_variance=0.0,
        rng=np.random.default_rng(20261020),
        obstacle_map=occupancy,
    )
    observations = sensor.collect(
        _Team([_Agent(0, center, 0.0)]), np.ones(occupancy.shape), timestamp=0.0
    )
    accepted = np.asarray([item.position for item in observations], dtype=float)

    figure, axis = plt.subplots(figsize=(7.2, 5.6), constrained_layout=True)
    axis.imshow(
        occupancy,
        origin="lower",
        extent=(-0.5, occupancy.shape[1] - 0.5, -0.5, occupancy.shape[0] - 0.5),
        cmap="Greys",
        vmin=0,
        vmax=1,
        interpolation="nearest",
    )
    axis.add_patch(
        Circle(
            center,
            sensing_range,
            fill=False,
            linestyle="--",
            linewidth=1.5,
            edgecolor="#555555",
            label="Nominal sensing range",
        )
    )
    for point, is_visible in zip(probes, visible, strict=True):
        color = "#1b9e77" if is_visible else "#d95f02"
        axis.plot(
            (center[0], point[0]),
            (center[1], point[1]),
            color=color,
            linewidth=1.3,
            alpha=0.85,
        )
    axis.scatter(
        probes[visible, 0],
        probes[visible, 1],
        marker="o",
        s=52,
        color="#1b9e77",
        label="Visible probe",
        zorder=4,
    )
    axis.scatter(
        probes[~visible, 0],
        probes[~visible, 1],
        marker="x",
        s=60,
        linewidth=2.0,
        color="#d95f02",
        label="Occluded probe",
        zorder=4,
    )
    if accepted.size:
        axis.scatter(
            accepted[:, 0],
            accepted[:, 1],
            marker=".",
            s=24,
            color="#377eb8",
            label="Collected sensor sample",
            zorder=3,
        )
    axis.scatter(
        center[0],
        center[1],
        marker="*",
        s=180,
        color="#984ea3",
        edgecolor="white",
        linewidth=0.7,
        label="Sensor",
        zorder=5,
    )
    axis.set(
        xlim=(-0.5, occupancy.shape[1] - 0.5),
        ylim=(-0.5, occupancy.shape[0] - 0.5),
        xlabel="x [map units]",
        ylabel="y [map units]",
        title="Obstacle-aware range and line-of-sight sampling",
    )
    axis.set_aspect("equal")
    axis.legend(loc="upper left", framealpha=0.95, fontsize=8)
    output_path.parent.mkdir(parents=True, exist_ok=True)
    figure.savefig(output_path, dpi=180)
    plt.close(figure)
    return output_path


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--output",
        type=Path,
        default=Path("docs/assets/line_of_sight_sampling_milestone.png"),
    )
    return parser.parse_args()


def main() -> None:
    arguments = parse_args()
    print(render_line_of_sight_sampling(arguments.output))


if __name__ == "__main__":
    main()
