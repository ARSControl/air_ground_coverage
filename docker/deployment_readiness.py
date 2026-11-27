"""Read-only readiness evaluation for the three-drone SITL pipeline."""

import math

from docker.deployment_command_gate import accepted_velocity
from docker.deployment_settings import DeploymentSettings, age_ok


def evaluate_readiness(
    manifest,
    scenario_hash,
    now,
    status,
    frames,
    agents,
    poses,
    plans,
    *,
    require_mission=False,
):
    settings = DeploymentSettings.from_manifest(manifest)
    reasons = []

    def fresh(packet, age):
        try:
            stamp = float(packet["timestamp"])
            return (
                packet["scenario_hash"] == scenario_hash
                and age_ok(now, stamp, age, settings.clock_skew)
            )
        except (KeyError, TypeError, ValueError):
            return False

    retention = manifest.get("estimator", {}).get("retention", {})
    replacement_active = (
        retention.get("policy") == "paper_epistemic"
        and retention.get("on_full") == "information"
        and retention.get("max_total_samples") is not None
    )

    def fidelity_contributed(fidelity):
        if status.get(f"{fidelity}_sample_count", 0) > 0:
            return True
        history = status.get("sample_filter", {})
        return bool(
            replacement_active
            and isinstance(history, dict)
            and history.get("enabled") is True
            and history.get(f"accepted_{fidelity}", 0) > 0
        )

    def mission_warmup():
        # After a mission-start data reset the buffers are empty until the first
        # scheduled update; the previous posterior stays published meanwhile.
        data = status.get("mission_data")
        try:
            elapsed = now - float(data["started_at"])
            grace = 2 * float(manifest["estimator"]["update_period_s"]) + 1.0
            return math.isfinite(elapsed) and 0 <= elapsed <= grace
        except (KeyError, TypeError, ValueError):
            return False

    if not fresh(status, 2.0):
        reasons.append("central status missing, stale or mismatched")
    elif status.get("posterior_version", 0) < 1 or (
        not mission_warmup()
        and (
            status.get("low_sample_count", 0) + status.get("high_sample_count", 0) < 1
            or not fidelity_contributed("low")
            or not fidelity_contributed("high")
        )
    ):
        reasons.append("central estimator needs both fidelities and a valid posterior")
    offsets = frames.get("offsets", {}) if isinstance(frames, dict) else {}
    frame_session = frames.get("session") if isinstance(frames, dict) else None
    if (
        not fresh(frames, 1.0)
        or not math.isfinite(frames.get("expires_at", float("nan")))
        or frames["expires_at"] <= now
    ):
        reasons.append("frame offsets missing, stale or expired")
        offsets = {}
    vehicles = {}
    for vehicle in manifest["vehicles"]:
        vid = vehicle["id"]
        agent, pose, plan = agents.get(vid), poses.get(vid), plans.get(vid)
        if frame_session is not None and any(
            not isinstance(packet, dict) or packet.get("frame_session") != frame_session
            for packet in (agent, pose, plan)
        ):
            reasons.append(f"{vid}: stale or mismatched registration session")
        if vid not in offsets:
            reasons.append(f"{vid}: no current registered offset")
        if not fresh(agent, 2.0):
            reasons.append(f"{vid}: agent status missing or stale")
        else:
            for name in ("registered", "pose_valid", "altitude_ok"):
                if agent.get(name) is not True:
                    reasons.append(f"{vid}: {name} is false")
            if agent.get("state") not in (
                {"MISSION"} if require_mission else {"HOLD", "MISSION"}
            ):
                reasons.append(f"{vid}: wrong MULLET state")
            if require_mission and (
                not agent.get("commands_enabled")
                or not agent.get("commands_sent", 0)
                or not isinstance(agent.get("last_command_time"), (float, int))
                or not age_ok(now, float(agent["last_command_time"]), settings.pose_age,
                              settings.clock_skew)
            ):
                reasons.append(f"{vid}: no fresh command stream")
        if not fresh(pose, settings.pose_age):
            reasons.append(f"{vid}: map pose missing or stale")
        if (
            not fresh(plan, settings.plan_expiry)
            or accepted_velocity(
                plan,
                scenario_hash,
                vid,
                now,
                registered=True,
                mission=True,
                max_speed=settings.max_speed_for_role(vehicle["role"]),
                position=pose.get("position") if isinstance(pose, dict) else None,
                bounds=settings.bounds,
                margin=settings.margin,
                horizon=settings.horizon,
                clock_skew=settings.clock_skew,
            )
            is None
        ):
            reasons.append(f"{vid}: no bounded fresh velocity proposal")
        vehicles[vid] = {
            "role": vehicle["role"],
            "agent": agent,
            "pose": pose,
            "plan": plan,
            "offset": offsets.get(vid),
        }
    return {
        "ready": not reasons,
        "timestamp": now,
        "scenario_hash": scenario_hash,
        "require_mission": require_mission,
        "reasons": reasons,
        "central": status,
        "vehicles": vehicles,
    }


class CommandStats:
    """Constant-memory statistics of received command times for one vehicle.

    Replaces storing every timestamp: recorder reports are called at about
    20 Hz, and recomputing gaps over a growing list made their cost grow with
    mission length until the recorder fell behind and dropped messages.
    """

    def __init__(self):
        self.received = 0
        self.first = None
        self.last = None
        self.max_gap = None

    def add(self, time):
        if self.last is not None:
            gap = time - self.last
            self.max_gap = gap if self.max_gap is None else max(self.max_gap, gap)
        if self.first is None:
            self.first = time
        self.last = time
        self.received += 1

    def summary(self):
        return {
            "received": self.received,
            "last_received_at": self.last,
            "max_gap_s": self.max_gap,
            "mean_rate_hz": (self.received - 1) / (self.last - self.first)
            if self.received > 1 and self.last > self.first
            else None,
        }


def stale_command_reasons(commands, now, max_age):
    """Mission-health reasons for vehicles whose last observed command is older
    than ``max_age`` s (or that never sent one). ``commands`` maps vehicle ids to
    :class:`CommandStats`."""
    return [
        f"{vehicle}: no observed fresh ROS command"
        for vehicle, stats in commands.items()
        if stats.last is None or now - stats.last > max_age
    ]
