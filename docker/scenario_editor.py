"""Pure logic for the browser scenario editor: no ROS, no HTTP, no flight clients.

Coordinates follow the scenario convention: ``center_m = [north, east]`` in the
shared map frame, which is the first scenario vehicle's local NED frame.
"""

from copy import deepcopy
import math
from pathlib import Path
import re

import numpy as np
import yaml

from docker.deployment_obstacle_filter import ObstacleFilter
from docker.deployment_settings import DeploymentSettings
from docker.validate_deployment import validate
from src.core.deployment_scenario import build_scenario
from src.core.global_reference import geodetic_to_local_ne

SCENARIO_ID = re.compile(r"[A-Za-z0-9][A-Za-z0-9_-]{0,79}")
MAX_ITEMS = 64
HEARTBEAT_MAX_AGE_S = 2.0


def _finite(value, name, *, positive=False, nonnegative=False):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{name} must be a number")
    value = float(value)
    if not math.isfinite(value) or (positive and value <= 0) or (nonnegative and value < 0):
        raise ValueError(f"invalid {name}")
    return value


def _items(raw, name, keys):
    if not isinstance(raw, list) or len(raw) > MAX_ITEMS:
        raise ValueError(f"{name} must be a list of at most {MAX_ITEMS} items")
    for item in raw:
        if not isinstance(item, dict) or set(item) != set(keys):
            raise ValueError(f"each {name[:-1]} needs exactly {sorted(keys)}")
    return raw


def scenario_id_error(base, scenario_id):
    if not isinstance(scenario_id, str) or not SCENARIO_ID.fullmatch(scenario_id):
        return "scenario_id: start with a letter or digit; use letters, digits, '_' or '-' (max 80)"
    if scenario_id == base["scenario_id"]:
        return "scenario_id: choose a new name; the base scenario is never overwritten"
    return None


def apply_edits(base, edits):
    """Return a new manifest with only scenario_id, obstacles and field components replaced."""
    if not isinstance(edits, dict):
        raise ValueError("edits must be an object")
    scenario_id = edits.get("scenario_id")
    problem = scenario_id_error(base, scenario_id)
    if problem:
        raise ValueError(problem)
    obstacles = _items(edits.get("obstacles"), "obstacles", ("north", "east", "radius"))
    components = _items(edits.get("components"), "components", ("north", "east", "sigma", "amplitude"))
    if not components:
        raise ValueError("the density field needs at least one Gaussian component")
    manifest = deepcopy(base)
    manifest["scenario_id"] = scenario_id
    manifest["map"]["obstacles"] = dict(kind="circles", circles=[
        dict(center_m=[_finite(o["north"], "obstacle north"), _finite(o["east"], "obstacle east")],
             radius_m=_finite(o["radius"], "obstacle radius", positive=True))
        for o in obstacles
    ])
    manifest["field"]["components"] = [
        dict(center_m=[_finite(c["north"], "component north"), _finite(c["east"], "component east")],
             sigma_m=_finite(c["sigma"], "component sigma", positive=True),
             amplitude=_finite(c["amplitude"], "component amplitude", nonnegative=True))
        for c in components
    ]
    if not any(c["amplitude"] > 0 for c in manifest["field"]["components"]):
        raise ValueError("at least one component needs a positive amplitude")
    return manifest


def geometry(manifest):
    settings = DeploymentSettings.from_manifest(manifest)
    cbf = manifest["control"].get("obstacle_cbf", {})
    return dict(north=list(settings.bounds[0]), east=list(settings.bounds[1]),
                resolution=float(manifest["map"]["resolution_m"]), margin=settings.margin,
                clearance=float(cbf.get("clearance_m", 0.0)) if cbf.get("enabled") else 0.0)


def editor_state(manifest):
    """Everything the page draws; the field comes from build_scenario itself."""
    built = build_scenario(manifest)
    grid = manifest["map"]
    rows, cols = grid["shape_rows_columns"]
    res = float(grid["resolution_m"])
    north = [float(grid["origin_m"][0] + i * res) for i in range(cols)]
    east = [float(grid["origin_m"][1] + j * res) for j in range(rows)]
    return dict(
        scenario_id=manifest["scenario_id"],
        scenario_hash=built.scenario_hash,
        geometry=geometry(manifest),
        obstacles=[dict(north=float(c["center_m"][0]), east=float(c["center_m"][1]),
                        radius=float(c["radius_m"])) for c in grid["obstacles"]["circles"]],
        components=[dict(north=float(c["center_m"][0]), east=float(c["center_m"][1]),
                         sigma=float(c["sigma_m"]), amplitude=float(c["amplitude"]))
                    for c in manifest["field"]["components"]],
        vehicles=[dict(id=v["id"], role=v["role"]) for v in manifest["vehicles"]],
        # values[i][j] is at (north[i], east[j]); build_scenario indexes [east, north].
        field=dict(north=north, east=east, values=built.high_field.T.tolist()),
    )


def check(manifest, drones=()):
    """Run the deployment validators plus editor-specific placement checks."""
    errors, warnings = [], []
    try:
        build_scenario(manifest)
        DeploymentSettings.from_manifest(manifest)
        for role in {v["role"] for v in manifest["vehicles"]}:
            ObstacleFilter(manifest, role)
        validate(manifest, "laptop")
        for vehicle in manifest["vehicles"]:
            validate(manifest, "drone", vehicle["id"])
    except ValueError as exc:
        return dict(errors=[f"deployment validation: {exc}"], warnings=warnings)
    g = geometry(manifest)
    lo_n, hi_n = g["north"][0] + g["margin"], g["north"][1] - g["margin"]
    lo_e, hi_e = g["east"][0] + g["margin"], g["east"][1] - g["margin"]
    inside = lambda n, e: lo_n <= n <= hi_n and lo_e <= e <= hi_e
    circles = manifest["map"]["obstacles"]["circles"]
    for k, c in enumerate(circles, 1):
        n, e = c["center_m"]
        if not inside(n, e):
            errors.append(f"obstacle {k} center ({n:.1f}, {e:.1f}) is outside the geofenced map")
    for k, c in enumerate(manifest["field"]["components"], 1):
        n, e = c["center_m"]
        if not inside(n, e):
            warnings.append(f"Gaussian {k} center ({n:.1f}, {e:.1f}) is outside the geofenced map")
    for drone in drones:
        if not drone.get("valid"):
            continue
        n, e = drone["north"], drone["east"]
        if not inside(n, e):
            warnings.append(f"{drone['id']} at ({n:.1f}, {e:.1f}) is outside the geofenced map")
        if drone.get("role") != "ground":
            continue  # The obstacle CBF and occlusion apply only to ground-role robots.
        for k, c in enumerate(circles, 1):
            limit = c["radius_m"] + g["clearance"]
            if math.dist((n, e), c["center_m"]) < limit:
                errors.append(f"{drone['id']} at ({n:.1f}, {e:.1f}) is within obstacle {k} "
                              f"radius + clearance ({limit:.1f} m)")
    return dict(errors=errors, warnings=warnings)


def heartbeat_positions(manifest, heartbeats, now, max_age=HEARTBEAT_MAX_AGE_S):
    """Map-frame positions: reference local pose plus geodetic offset (as preview ground_frame).

    ``heartbeats`` maps vehicle id to dict(x, y, lat, lon, stamp, state, armed,
    landed, local_valid, global_valid, failsafe). Read-only display aid; not a
    flight-validated registration.
    """
    vehicles = manifest["vehicles"]
    ref_id = vehicles[0]["id"]

    def usable(beat):
        if beat is None:
            return "no heartbeat"
        if not 0 <= now - beat["stamp"] <= max_age:
            return "stale heartbeat"
        if not (beat["local_valid"] and beat["global_valid"]):
            return "invalid local/global position"
        values = (beat["x"], beat["y"], beat["lat"], beat["lon"])
        if not all(math.isfinite(v) for v in values) or abs(beat["lat"]) > 90 or abs(beat["lon"]) > 180:
            return "non-finite position"
        return None

    ref = heartbeats.get(ref_id)
    ref_problem = usable(ref)
    result = []
    for vehicle in vehicles:
        vid, beat = vehicle["id"], heartbeats.get(vehicle["id"])
        row = dict(id=vid, role=vehicle["role"], valid=False, north=None, east=None,
                   state=None if beat is None else beat["state"],
                   landed=None if beat is None else beat["landed"])
        problem = usable(beat)
        if problem is None and ref_problem is not None:
            problem = f"reference {ref_id}: {ref_problem}"
        if problem is None:
            offset = geodetic_to_local_ne((beat["lat"], beat["lon"], 0.0), (ref["lat"], ref["lon"], 0.0))
            row.update(valid=True, north=float(ref["x"] + offset[0]), east=float(ref["y"] + offset[1]))
            problem = "ok" if beat["landed"] else "airborne (geodetic projection, not registration)"
            if beat.get("failsafe"):
                problem = "PX4 failsafe"
        row["status"] = problem
        result.append(row)
    return result


def load(path):
    manifest = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
    build_scenario(manifest)
    return manifest


def save(manifest, directory, *, comment=None):
    """Write <scenario_id>.yaml into directory; never overwrites an existing file."""
    if check(manifest)["errors"]:
        raise ValueError("scenario has validation errors")
    directory = Path(directory)
    path = directory / f"{manifest['scenario_id']}.yaml"
    if path.resolve().parent != directory.resolve():
        raise ValueError("invalid output path")
    header = "# Created with docker/scenario_editor_server.py"
    if comment:
        header += f" from {comment}"
    text = header + "\n" + yaml.safe_dump(manifest, sort_keys=False)
    with path.open("x", encoding="utf-8") as stream:  # 'x' raises FileExistsError
        stream.write(text)
    return path
