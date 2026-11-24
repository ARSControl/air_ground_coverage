"""Plot illustrative aerial and ground observations of one synthetic field."""

from __future__ import annotations

import argparse
from dataclasses import dataclass
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np


DEFAULT_EXTENT = 10.0
DEFAULT_AERIAL_RESOLUTION = 1.0
DEFAULT_GROUND_RESOLUTION = 0.1
DEFAULT_DPI = 300
DEFAULT_AERIAL_OUTPUT = Path("paper/pics/aerial_observation.pdf")
DEFAULT_GROUND_OUTPUT = Path("paper/pics/ground_observation.pdf")
DEFAULT_ESTIMATE_OUTPUT = Path("paper/pics/density_estimate.pdf")
DEFAULT_UNCERTAINTY_OUTPUT = Path("paper/pics/mfgp_uncertainty.pdf")
DEFAULT_FULL_WIDTH = 30.0
DEFAULT_FULL_HEIGHT = 20.0
DEFAULT_FULL_RESOLUTION = 0.1
DEFAULT_OBSERVATION_X = 3.0
DEFAULT_OBSERVATION_Y = 5.0


@dataclass(frozen=True)
class ObservationGrid:
    """Cell-centered samples of the illustrative scalar field."""

    edges: np.ndarray
    x: np.ndarray
    y: np.ndarray
    values: np.ndarray
    resolution: float


@dataclass(frozen=True)
class FullDomainMaps:
    """Illustrative posterior mean, uncertainty, and observation support."""

    x_edges: np.ndarray
    y_edges: np.ndarray
    estimate: np.ndarray
    uncertainty: np.ndarray
    observation_weight: np.ndarray


def synthetic_field(
    x: np.ndarray, y: np.ndarray, *, extent: float = DEFAULT_EXTENT
) -> np.ndarray:
    """Evaluate one deterministic isotropic Gaussian peak."""
    center = 0.35 * extent
    standard_deviation = 0.14 * extent
    squared_radius = (x - center) ** 2 + (y - center) ** 2
    return np.exp(-0.5 * squared_radius / standard_deviation**2)


def observation_grid(extent: float, resolution: float) -> ObservationGrid:
    """Sample the synthetic field at cell centers of a square observation grid."""
    if (
        isinstance(extent, bool)
        or isinstance(resolution, bool)
        or not np.isfinite(extent)
        or not np.isfinite(resolution)
        or extent <= 0.0
        or resolution <= 0.0
    ):
        raise ValueError("extent and resolution must be positive finite numbers")
    cell_count_float = extent / resolution
    cell_count = int(round(cell_count_float))
    if cell_count < 1 or not np.isclose(cell_count_float, cell_count):
        raise ValueError("resolution must divide the observation extent exactly")

    edges = np.linspace(0.0, extent, cell_count + 1)
    centers = 0.5 * (edges[:-1] + edges[1:])
    x, y = np.meshgrid(centers, centers)
    values = synthetic_field(x, y, extent=extent)
    return ObservationGrid(edges, x, y, values, float(resolution))


def full_domain_maps(
    *,
    width: float = DEFAULT_FULL_WIDTH,
    height: float = DEFAULT_FULL_HEIGHT,
    resolution: float = DEFAULT_FULL_RESOLUTION,
    observation_x: float = DEFAULT_OBSERVATION_X,
    observation_y: float = DEFAULT_OBSERVATION_Y,
    observation_extent: float = DEFAULT_EXTENT,
) -> FullDomainMaps:
    """Build illustrative full-domain posterior mean and uncertainty maps."""
    x_edges = _regular_edges(width, resolution, "width")
    y_edges = _regular_edges(height, resolution, "height")
    if (
        not np.isfinite(observation_x)
        or not np.isfinite(observation_y)
        or observation_x < 0.0
        or observation_y < 0.0
        or observation_x + observation_extent > width
        or observation_y + observation_extent > height
    ):
        raise ValueError("observation patch must lie inside the full domain")

    x_centers = 0.5 * (x_edges[:-1] + x_edges[1:])
    y_centers = 0.5 * (y_edges[:-1] + y_edges[1:])
    x, y = np.meshgrid(x_centers, y_centers)
    footprint_radius = 0.5 * observation_extent
    footprint_center_x = observation_x + footprint_radius
    footprint_center_y = observation_y + footprint_radius
    fade_length = 0.3 * observation_extent
    radial_distance = np.hypot(x - footprint_center_x, y - footprint_center_y)
    distance_from_observed_patch = np.maximum(radial_distance - footprint_radius, 0.0)
    observation_weight = np.exp(
        -0.5 * (distance_from_observed_patch / fade_length) ** 2
    )
    observed_field = synthetic_field(
        x - observation_x,
        y - observation_y,
        extent=observation_extent,
    )
    prior_mean = (
        0.43
        + 0.04 * np.sin(2.0 * np.pi * x / width) * np.cos(2.0 * np.pi * y / height)
        + 0.02 * y / height
    )
    estimate = (
        observation_weight * observed_field + (1.0 - observation_weight) * prior_mean
    )
    uncertainty = 0.92 - 0.87 * observation_weight
    return FullDomainMaps(
        x_edges=x_edges,
        y_edges=y_edges,
        estimate=estimate,
        uncertainty=uncertainty,
        observation_weight=observation_weight,
    )


def _regular_edges(length: float, resolution: float, name: str) -> np.ndarray:
    if (
        isinstance(length, bool)
        or isinstance(resolution, bool)
        or not np.isfinite(length)
        or not np.isfinite(resolution)
        or length <= 0.0
        or resolution <= 0.0
    ):
        raise ValueError(f"{name} and resolution must be positive finite numbers")
    cell_count_float = length / resolution
    cell_count = int(round(cell_count_float))
    if cell_count < 1 or not np.isclose(cell_count_float, cell_count):
        raise ValueError(f"resolution must divide {name} exactly")
    return np.linspace(0.0, length, cell_count + 1)


def plot_observation_resolution(
    aerial_output_path: str | Path,
    ground_output_path: str | Path,
    *,
    extent: float = DEFAULT_EXTENT,
    aerial_resolution: float = DEFAULT_AERIAL_RESOLUTION,
    ground_resolution: float = DEFAULT_GROUND_RESOLUTION,
    dpi: int = DEFAULT_DPI,
) -> tuple[Path, Path]:
    """Render separate same-footprint LOW- and HIGH-resolution heatmaps."""
    if isinstance(dpi, bool) or not isinstance(dpi, int) or dpi < 72:
        raise ValueError("dpi must be an integer of at least 72")
    aerial = observation_grid(extent, aerial_resolution)
    ground = observation_grid(extent, ground_resolution)
    if aerial_resolution <= ground_resolution:
        raise ValueError("aerial resolution must be coarser than ground resolution")
    aerial_destination = Path(aerial_output_path)
    ground_destination = Path(ground_output_path)
    if not aerial_destination.name or not ground_destination.name:
        raise ValueError("both output paths must name files")
    if aerial_destination == ground_destination:
        raise ValueError("aerial and ground output paths must be different")

    _save_heatmap(
        aerial_destination,
        aerial.edges,
        aerial.edges,
        aerial.values,
        cmap="YlOrRd",
        dpi=dpi,
    )
    _save_heatmap(
        ground_destination,
        ground.edges,
        ground.edges,
        ground.values,
        cmap="YlOrRd",
        dpi=dpi,
    )
    return aerial_destination, ground_destination


def plot_full_domain_maps(
    estimate_output_path: str | Path,
    uncertainty_output_path: str | Path,
    *,
    width: float = DEFAULT_FULL_WIDTH,
    height: float = DEFAULT_FULL_HEIGHT,
    resolution: float = DEFAULT_FULL_RESOLUTION,
    observation_x: float = DEFAULT_OBSERVATION_X,
    observation_y: float = DEFAULT_OBSERVATION_Y,
    observation_extent: float = DEFAULT_EXTENT,
    dpi: int = DEFAULT_DPI,
) -> tuple[Path, Path]:
    """Render separate full-domain estimate and normalized uncertainty maps."""
    if isinstance(dpi, bool) or not isinstance(dpi, int) or dpi < 72:
        raise ValueError("dpi must be an integer of at least 72")
    estimate_destination = Path(estimate_output_path)
    uncertainty_destination = Path(uncertainty_output_path)
    if not estimate_destination.name or not uncertainty_destination.name:
        raise ValueError("both output paths must name files")
    if estimate_destination == uncertainty_destination:
        raise ValueError("estimate and uncertainty output paths must be different")
    maps = full_domain_maps(
        width=width,
        height=height,
        resolution=resolution,
        observation_x=observation_x,
        observation_y=observation_y,
        observation_extent=observation_extent,
    )
    _save_heatmap(
        estimate_destination,
        maps.x_edges,
        maps.y_edges,
        maps.estimate,
        cmap="YlOrRd",
        dpi=dpi,
    )
    _save_heatmap(
        uncertainty_destination,
        maps.x_edges,
        maps.y_edges,
        maps.uncertainty,
        cmap="Greys",
        dpi=dpi,
    )
    return estimate_destination, uncertainty_destination


def _save_heatmap(
    destination: Path,
    x_edges: np.ndarray,
    y_edges: np.ndarray,
    values: np.ndarray,
    *,
    cmap: str,
    dpi: int,
) -> None:
    width = float(x_edges[-1] - x_edges[0])
    height = float(y_edges[-1] - y_edges[0])
    figure_height = 3.55
    figure, axis = plt.subplots(figsize=(figure_height * width / height, figure_height))
    figure.subplots_adjust(left=0.0, right=1.0, bottom=0.0, top=1.0)
    axis.pcolormesh(
        x_edges,
        y_edges,
        values,
        shading="flat",
        cmap=cmap,
        vmin=0.0,
        vmax=1.0,
        edgecolors="none",
        linewidth=0.0,
        rasterized=True,
    )
    axis.set_aspect("equal", adjustable="box")
    axis.set_xlim(float(x_edges[0]), float(x_edges[-1]))
    axis.set_ylim(float(y_edges[0]), float(y_edges[-1]))
    axis.set_axis_off()
    destination.parent.mkdir(parents=True, exist_ok=True)
    figure.savefig(destination, dpi=dpi, facecolor="white")
    plt.close(figure)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--aerial-output", type=Path, default=DEFAULT_AERIAL_OUTPUT)
    parser.add_argument("--ground-output", type=Path, default=DEFAULT_GROUND_OUTPUT)
    parser.add_argument("--estimate-output", type=Path, default=DEFAULT_ESTIMATE_OUTPUT)
    parser.add_argument(
        "--uncertainty-output", type=Path, default=DEFAULT_UNCERTAINTY_OUTPUT
    )
    parser.add_argument("--extent", type=float, default=DEFAULT_EXTENT)
    parser.add_argument(
        "--aerial-resolution", type=float, default=DEFAULT_AERIAL_RESOLUTION
    )
    parser.add_argument(
        "--ground-resolution", type=float, default=DEFAULT_GROUND_RESOLUTION
    )
    parser.add_argument("--full-width", type=float, default=DEFAULT_FULL_WIDTH)
    parser.add_argument("--full-height", type=float, default=DEFAULT_FULL_HEIGHT)
    parser.add_argument(
        "--full-resolution", type=float, default=DEFAULT_FULL_RESOLUTION
    )
    parser.add_argument("--observation-x", type=float, default=DEFAULT_OBSERVATION_X)
    parser.add_argument("--observation-y", type=float, default=DEFAULT_OBSERVATION_Y)
    parser.add_argument("--dpi", type=int, default=DEFAULT_DPI)
    return parser.parse_args()


def main() -> None:
    arguments = parse_args()
    aerial_output, ground_output = plot_observation_resolution(
        arguments.aerial_output,
        arguments.ground_output,
        extent=arguments.extent,
        aerial_resolution=arguments.aerial_resolution,
        ground_resolution=arguments.ground_resolution,
        dpi=arguments.dpi,
    )
    print(f"aerial_observation_plot={aerial_output}")
    print(f"ground_observation_plot={ground_output}")
    estimate_output, uncertainty_output = plot_full_domain_maps(
        arguments.estimate_output,
        arguments.uncertainty_output,
        width=arguments.full_width,
        height=arguments.full_height,
        resolution=arguments.full_resolution,
        observation_x=arguments.observation_x,
        observation_y=arguments.observation_y,
        observation_extent=arguments.extent,
        dpi=arguments.dpi,
    )
    print(f"density_estimate_plot={estimate_output}")
    print(f"mfgp_uncertainty_plot={uncertainty_output}")


if __name__ == "__main__":
    main()
