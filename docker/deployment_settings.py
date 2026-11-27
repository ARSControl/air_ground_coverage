"""Explicit deployment settings shared by the ROS processes."""

from dataclasses import dataclass
import math
import os
import re


def valid_vehicle_namespace(namespace):
    return isinstance(namespace, str) and (
        namespace == '/'
        or re.fullmatch(r'/[A-Za-z_][A-Za-z0-9_]*(/[A-Za-z_][A-Za-z0-9_]*)*', namespace)
        is not None
    )


def vehicle_endpoint(namespace, suffix):
    """Resolve a relative MULLET endpoint under a validated ROS namespace."""
    if not valid_vehicle_namespace(namespace) or not isinstance(suffix, str) or re.fullmatch(
        r'[A-Za-z_][A-Za-z0-9_]*', suffix
    ) is None:
        raise ValueError('invalid vehicle namespace or endpoint')
    return namespace.rstrip('/') + '/' + suffix


MAX_CLOCK_SKEW_LIMIT_S = 0.1


def clock_skew_from_manifest(manifest):
    """Tolerated cross-host clock offset (s) from ``time.max_clock_skew_s``.

    Missing means 0.0: a timestamp from the future is rejected, the original
    single-host behavior. Hosts must still share a synchronized system clock.
    """
    raw = (manifest.get("time") or {}).get("max_clock_skew_s", 0.0)
    if isinstance(raw, bool):
        raise ValueError("max_clock_skew_s must be a number")
    try:
        skew = float(raw)
    except (TypeError, ValueError) as exc:
        raise ValueError("max_clock_skew_s must be a number") from exc
    if not math.isfinite(skew) or not 0.0 <= skew <= MAX_CLOCK_SKEW_LIMIT_S:
        raise ValueError(
            f"max_clock_skew_s must be within [0, {MAX_CLOCK_SKEW_LIMIT_S}] s"
        )
    return skew


DEFAULT_OBSERVED_COMMAND_MAX_AGE_S = 0.25
MAX_OBSERVED_COMMAND_MAX_AGE_S = 5.0


def observed_command_max_age_from_manifest(manifest):
    """Mission-health limit (s) on the age of the last vehicle command seen by
    the laptop-side mission runner, from ``time.observed_command_max_age_s``.

    Missing means 0.25 s, the original single-host behavior. It only governs the
    monitor's abort decision; on-vehicle command watchdogs are unaffected.
    """
    raw = (manifest.get("time") or {}).get(
        "observed_command_max_age_s", DEFAULT_OBSERVED_COMMAND_MAX_AGE_S
    )
    if isinstance(raw, bool):
        raise ValueError("observed_command_max_age_s must be a number")
    try:
        value = float(raw)
    except (TypeError, ValueError) as exc:
        raise ValueError("observed_command_max_age_s must be a number") from exc
    if not math.isfinite(value) or not 0.0 < value <= MAX_OBSERVED_COMMAND_MAX_AGE_S:
        raise ValueError(
            f"observed_command_max_age_s must be within (0, {MAX_OBSERVED_COMMAND_MAX_AGE_S}] s"
        )
    return value


def age_ok(now, stamp, max_age, clock_skew=0.0):
    """Accept ``-clock_skew <= now - stamp <= max_age`` (finite values only)."""
    if not all(math.isfinite(v) for v in (now, stamp, max_age, clock_skew)):
        return False
    return -clock_skew <= now - stamp <= max_age


def scenario_path():
    return os.environ.get(
        "MFGP_SCENARIO", "/opt/mfgp/docker/scenarios/sitl_three_drone.yaml"
    )


@dataclass(frozen=True)
class DeploymentSettings:
    bounds: tuple
    command_hz: float
    planner_period: float
    max_speed: float
    plan_expiry: float
    altitude_tolerance: float
    margin: float
    horizon: float
    pose_age: float
    observation_age: float
    require_lease: bool = True
    role_max_speeds: tuple = ()
    clock_skew: float = 0.0

    def max_speed_for_role(self, role):
        if role not in {"aerial", "ground"}:
            raise ValueError("unsupported vehicle role")
        return dict(self.role_max_speeds).get(role, self.max_speed)

    @classmethod
    def from_manifest(cls, manifest):
        try:
            control, timing, grid = (
                manifest["control"],
                manifest["time"],
                manifest["map"],
            )
            if timing["clock_domain"] != "system":
                raise ValueError("current deployment requires a common system clock")
            keys = (
                "command_stream_hz",
                "planner_period_s",
                "max_speed_mps",
                "plan_expiry_s",
                "altitude_tolerance_m",
                "geofence_margin_m",
                "stopping_horizon_s",
            )
            values = [float(control[k]) for k in keys]
            values += [
                float(timing["max_pose_age_s"]),
                float(timing["max_observation_age_s"]),
            ]
            vehicles = manifest["vehicles"]
            ids, namespaces = set(), set()
            for vehicle in vehicles:
                vid, namespace = vehicle["id"], vehicle["namespace"]
                altitude = float(vehicle["altitude_m"])
                if (
                    not isinstance(vid, str)
                    or re.fullmatch(r"[A-Za-z_][A-Za-z0-9_]*", vid) is None
                    or vid in ids
                    or not valid_vehicle_namespace(namespace)
                    or namespace in namespaces
                    or not math.isfinite(altitude)
                    or altitude <= 0
                ):
                    raise ValueError(
                        "invalid or duplicate vehicle identity, namespace or altitude"
                    )
                ids.add(vid)
                namespaces.add(namespace)
            if not all(math.isfinite(v) and v > 0 for v in values) or values[3] > 2.0:
                raise ValueError("invalid deployment rates or limits")
            north, east = (float(v) for v in grid["origin_m"])
            rows, cols = grid["shape_rows_columns"]
            resolution = float(grid["resolution_m"])
            bounds = (
                (north, north + (cols - 1) * resolution),
                (east, east + (rows - 1) * resolution),
            )
            if not all(math.isfinite(v) for b in bounds for v in b) or any(
                b[1] - b[0] <= 2 * values[5] for b in bounds
            ):
                raise ValueError("invalid deployment bounds")
            require_lease = control.get("require_mission_lease", True)
            if not isinstance(require_lease, bool):
                raise ValueError("require_mission_lease must be boolean")
            role_limits = control.get("max_speed_by_role_mps", {})
            if not isinstance(role_limits, dict) or set(role_limits) - {
                "aerial",
                "ground",
            }:
                raise ValueError("invalid role speed mapping")
            parsed_limits = []
            for role, raw in role_limits.items():
                if isinstance(raw, bool):
                    raise ValueError("role speeds must be positive finite numbers")
                limit = float(raw)
                if not math.isfinite(limit) or limit <= 0:
                    raise ValueError("role speeds must be positive finite numbers")
                parsed_limits.append((role, limit))
            clock_skew = clock_skew_from_manifest(manifest)
            if clock_skew >= min(values[7], values[8], values[3]):
                raise ValueError("max_clock_skew_s must be below every freshness limit")
            return cls(bounds, *values, require_lease, tuple(parsed_limits), clock_skew)
        except (KeyError, TypeError, OverflowError) as exc:
            raise ValueError("incomplete deployment settings") from exc
