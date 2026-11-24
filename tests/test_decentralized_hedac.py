"""Deterministic contracts for range-limited decentralized aerial HEDAC."""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np
import pytest

from src.core.base import HEDACParams, MapLoader
from src.core.decentralized_hedac import DecentralizedHEDACAlgorithm
from src.core.hedac import HEDACAlgorithm
from src.coupled_config import load_coupled_configuration
from src.coupled_simulation import build_coupled_simulation
from src.models.agents import AgentTeam


@dataclass
class RecordingAgent:
    """Minimal stationary agent that records the HEDAC command it receives."""

    id: int
    position: np.ndarray
    heading: float = 0.0
    neighbors: list[int] = field(default_factory=list)
    commands: list[np.ndarray] = field(default_factory=list)

    @property
    def theta(self) -> float:
        return self.heading

    @property
    def x_hist(self) -> np.ndarray:
        return np.asarray([self.position], dtype=float)

    def track_velocity_and_heading(
        self,
        target_velocity: np.ndarray,
        target_heading: float,
        penalize_lateral: bool = True,
    ) -> None:
        del target_heading, penalize_lateral
        self.commands.append(np.array(target_velocity, dtype=float, copy=True))

    def clip_position(
        self,
        x_min: float,
        x_max: float,
        y_min: float,
        y_max: float,
    ) -> None:
        del x_min, x_max, y_min, y_max


def _params(*, communication_range: float = 2.0) -> HEDACParams:
    return HEDACParams.from_dict(
        {
            "simulation": {"num_agents": 3, "dt": 0.1},
            "heat_equation": {
                "alpha": 0.1,
                "source_strength": 1.0,
                "beta": 0.01,
                "local_cooling": 0.1,
                "cfl_safety": 0.9,
            },
            "agents": {
                "max_velocity": 1.0,
                "max_acceleration": 0.5,
                "max_angular_velocity": 1.0,
                "max_angular_acceleration": 1.0,
                "dt_agent": 0.1,
                "agent_radius": 1.0,
                "min_kernel_val": 0.01,
                "wall_avoidance_weight": 0.0,
            },
            "multi_agent": {"sensing_range": communication_range},
            "map": {"size": [11, 11], "resolution": 1.0},
            "gpr": {"min_samples": 100},
            "visualization": {"gp_debug": False},
        }
    )


def _goal() -> np.ndarray:
    grid_x, grid_y = np.meshgrid(np.arange(11), np.arange(11))
    values = np.exp(-((grid_x - 8.0) ** 2 + (grid_y - 5.0) ** 2) / 4.0)
    return values / values.sum()


def _team(third_position: tuple[float, float] = (8.0, 8.0)) -> AgentTeam:
    return AgentTeam(
        [
            RecordingAgent(0, np.array([2.0, 2.0])),
            RecordingAgent(1, np.array([3.0, 2.0])),
            RecordingAgent(2, np.asarray(third_position, dtype=float)),
        ]
    )


def _controller() -> DecentralizedHEDACAlgorithm:
    return DecentralizedHEDACAlgorithm(
        _params(), MapLoader(size=(11, 11), resolution=1.0), _goal()
    )


def test_local_coverage_aggregation_uses_only_current_range_neighbors() -> None:
    controller = _controller()
    team = _team()

    controller.step(team, update_legacy_gp=False)

    assert controller.control_mode == "decentralized"
    assert controller.neighbor_sets == ((1,), (0,), ())
    assert team.agents[0].neighbors == [1]
    assert team.agents[1].neighbors == [0]
    assert team.agents[2].neighbors == []

    own = controller.local_coverage_densities
    aggregate = controller.local_aggregate_coverage_densities
    grid_x, grid_y = np.meshgrid(np.arange(11), np.arange(11))
    support = (grid_x - 2.0) ** 2 + (grid_y - 2.0) ** 2 <= 2.0**2
    np.testing.assert_allclose(aggregate[0], own[0] + support * own[1])
    assert np.linalg.norm(aggregate[0] - own[0]) > 0.0
    np.testing.assert_array_equal(aggregate[2], own[2])


def test_remote_robot_history_cannot_change_local_heat_or_command() -> None:
    first = _controller()
    second = _controller()
    first_team = _team((8.0, 8.0))
    second_team = _team((9.0, 7.0))

    first.step(first_team, update_legacy_gp=False)
    second.step(second_team, update_legacy_gp=False)

    for index in (0, 1):
        np.testing.assert_array_equal(
            first.local_aggregate_coverage_densities[index],
            second.local_aggregate_coverage_densities[index],
        )
        np.testing.assert_array_equal(
            first.local_heat_fields[index], second.local_heat_fields[index]
        )
        np.testing.assert_array_equal(
            first_team.agents[index].commands[-1],
            second_team.agents[index].commands[-1],
        )


def test_neighbor_links_are_rebuilt_after_agents_leave_range() -> None:
    controller = _controller()
    team = _team()
    controller.step(team, update_legacy_gp=False)
    assert controller.neighbor_sets[0] == (1,)

    team.agents[1].position = np.array([7.0, 2.0])
    controller.step(team, update_legacy_gp=False)

    assert controller.neighbor_sets[0] == ()
    assert team.agents[0].neighbors == []
    np.testing.assert_array_equal(
        controller.local_aggregate_coverage_densities[0],
        controller.local_coverage_densities[0],
    )


def test_commands_do_not_depend_on_team_iteration_order() -> None:
    forward_controller = _controller()
    reverse_controller = _controller()
    forward_team = _team()
    reverse_team = AgentTeam(list(reversed(_team().agents)))

    forward_controller.step(forward_team, update_legacy_gp=False)
    reverse_controller.step(reverse_team, update_legacy_gp=False)

    forward_commands = {agent.id: agent.commands[-1] for agent in forward_team.agents}
    reverse_commands = {agent.id: agent.commands[-1] for agent in reverse_team.agents}
    for agent_id in forward_commands:
        np.testing.assert_array_equal(
            forward_commands[agent_id], reverse_commands[agent_id]
        )


def test_coupled_builder_selects_decentralized_controller_without_per_robot_gps() -> (
    None
):
    configuration = load_coupled_configuration(
        "configs/multifidelity_composition_smoke.yaml"
    )
    aerial_values = configuration.aerial.to_dict()
    aerial_values.setdefault("ergodic_control", {})["mode"] = "decentralized"
    aerial_values["simulation"]["num_agents"] = 2
    ground_values = configuration.ground.to_dict()
    ground_values["simulation"]["num_agents"] = 1

    simulation = build_coupled_simulation(
        HEDACParams.from_dict(aerial_values),
        HEDACParams.from_dict(ground_values),
        seed=104,
    )

    assert isinstance(simulation.hedac, DecentralizedHEDACAlgorithm)
    assert simulation.hedac.control_mode == "decentralized"
    assert simulation.coordinator is not None
    assert simulation.coordinator.estimator is not None
    simulation.step(0)
    assert len(simulation.hedac.local_coverage_densities) == 2
    assert all(not hasattr(state, "gp") for state in simulation.hedac._states.values())


def test_coupled_builder_defaults_to_existing_centralized_controller() -> None:
    configuration = load_coupled_configuration(
        "configs/multifidelity_composition_smoke.yaml"
    )
    aerial_values = configuration.aerial.to_dict()
    aerial_values.pop("ergodic_control", None)
    simulation = build_coupled_simulation(
        HEDACParams.from_dict(aerial_values), configuration.ground, seed=104
    )
    assert type(simulation.hedac) is HEDACAlgorithm
    assert simulation.hedac.control_mode == "centralized"


def test_coupled_builder_rejects_unknown_aerial_control_mode() -> None:
    configuration = load_coupled_configuration(
        "configs/multifidelity_composition_smoke.yaml"
    )
    aerial_values = configuration.aerial.to_dict()
    aerial_values.setdefault("ergodic_control", {})["mode"] = "telepathic"
    with pytest.raises(ValueError, match="ergodic_control.mode"):
        build_coupled_simulation(
            HEDACParams.from_dict(aerial_values), configuration.ground, seed=104
        )
