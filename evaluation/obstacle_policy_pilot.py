"""Small deterministic obstacle-policy pilot, not a full coverage comparison."""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np

from src.core.unicycle_cbf import filter_unicycle_speed, guard_unicycle_step
from src.coupled_simulation import _obstacle_repulsion, _step_unicycle_with_map_guard
from src.models.agents import UnicycleAgent


def run_pilot() -> dict:
    """Run an intentionally symmetric target-behind-obstacle scenario."""
    center = np.array([20.0, 20.0])
    radius = 2.0
    yy, xx = np.indices((41, 41))
    occupancy = ((xx - center[0]) ** 2 + (yy - center[1]) ** 2 <= radius**2).astype(int)
    results = {}
    for name in ("existing", "cbf"):
        agent = UnicycleAgent(np.array([10.0, 20.0]), 0, max_v=2, max_omega=1, dt=0.1)
        path = [agent.position.copy()]
        interventions = infeasible = stalled = 0
        for _ in range(200):
            displacement = np.array([30.0, 20.0]) - agent.position
            if name == "existing":
                displacement += _obstacle_repulsion(
                    occupancy, agent.position, 5.0
                ) * max(float(np.linalg.norm(displacement)), 1.0)
            distance = float(np.linalg.norm(displacement))
            target = float(np.arctan2(displacement[1], displacement[0]))
            error = float(
                np.arctan2(np.sin(target - agent.theta), np.cos(target - agent.theta))
            )
            speed = float(np.clip(distance * np.cos(error), -2, 2))
            omega = float(np.clip(2 * error, -1, 1))
            if name == "cbf":
                filtered = filter_unicycle_speed(
                    agent.position, agent.theta, speed, [center], [radius], 1, 2
                )
                if not filtered.feasible:
                    infeasible += 1
                    speed = 0.0
                else:
                    interventions += abs(filtered.speed - speed) > 1e-9
                    guarded = guard_unicycle_step(
                        agent.position,
                        agent.theta,
                        filtered.speed,
                        omega,
                        agent.dt,
                        [center],
                        [radius],
                    )
                    if guarded is None:
                        infeasible += 1
                        speed = 0.0
                    else:
                        speed = guarded
            executed = _step_unicycle_with_map_guard(agent, speed, omega, occupancy)
            stalled += abs(executed) < 1e-3
            path.append(agent.position.copy())
        trajectory = np.asarray(path)
        results[name] = {
            "trajectory": trajectory,
            "minimum_clearance": float(
                np.min(np.linalg.norm(trajectory - center, axis=1) - radius)
            ),
            "remaining_distance": float(np.linalg.norm(trajectory[-1] - [30, 20])),
            "stalled_steps": int(stalled),
            "cbf_interventions": int(interventions),
            "infeasible_steps": int(infeasible),
        }
    return results


def main() -> None:
    import matplotlib.pyplot as plt
    from matplotlib.patches import Circle

    parser = argparse.ArgumentParser()
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    result = run_pilot()
    fig, ax = plt.subplots()
    ax.add_patch(Circle((20, 20), 2, color="tab:red", alpha=0.3))
    for name, values in result.items():
        points = values["trajectory"]
        ax.plot(points[:, 0], points[:, 1], label=name)
        ax.scatter(*points[-1], marker="x")
    ax.scatter([30], [20], marker="*", label="target")
    ax.set(
        xlim=(9, 31), ylim=(14, 26), aspect="equal", title="Symmetric obstacle pilot"
    )
    ax.legend()
    fig.tight_layout()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(args.output, dpi=120)
    print(
        json.dumps(
            {
                k: {a: b for a, b in v.items() if a != "trajectory"}
                for k, v in result.items()
            },
            indent=2,
        )
    )


if __name__ == "__main__":
    main()
