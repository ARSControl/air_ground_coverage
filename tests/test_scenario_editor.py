"""Deterministic contracts for the browser scenario editor (no ROS, no browser)."""

import json
import threading
import urllib.request
from copy import deepcopy
from pathlib import Path

import numpy as np
import pytest
import yaml

from docker import scenario_editor as editor
from docker.preview_services import ground_frame
from docker.validate_deployment import validate
from src.core.deployment_scenario import build_scenario
from src.core.global_reference import geodetic_to_local_ne

BASE = Path("docker/scenarios/sitl_three_drone_two_obstacles.yaml")


def base():
    return yaml.safe_load(BASE.read_text())


def edits(**overrides):
    value = dict(
        scenario_id="editor_test",
        obstacles=[dict(north=30.0, east=5.0, radius=0.5)],
        components=[dict(north=10.0, east=40.0, sigma=3.0, amplitude=1.0)],
    )
    value.update(overrides)
    return value


def test_obstacle_round_trip_uses_north_east_axes():
    manifest = editor.apply_edits(base(), edits())
    assert manifest["map"]["obstacles"]["circles"] == [
        dict(center_m=[30.0, 5.0], radius_m=0.5)
    ]
    built = build_scenario(manifest)
    origin = manifest["map"]["origin_m"]
    res = manifest["map"]["resolution_m"]
    # build_scenario indexes [row = east, column = north].
    row, col = int((5.0 - origin[1]) / res), int((30.0 - origin[0]) / res)
    assert built.obstacle_map[row, col]
    assert not built.obstacle_map[col, row]
    state = editor.editor_state(manifest)
    assert state["obstacles"] == [dict(north=30.0, east=5.0, radius=0.5)]


def test_rendered_field_peak_is_at_component_in_north_east_layout():
    manifest = editor.apply_edits(base(), edits())
    field = editor.editor_state(manifest)["field"]
    values = np.asarray(field["values"])
    assert values.shape == (len(field["north"]), len(field["east"]))
    i, j = np.unravel_index(np.argmax(values), values.shape)
    assert field["north"][i] == pytest.approx(10.0)
    assert field["east"][j] == pytest.approx(40.0)
    expected = build_scenario(manifest).high_field.T
    assert np.allclose(values, expected)


def test_edits_preserve_everything_except_geometry_and_field():
    original = base()
    manifest = editor.apply_edits(original, edits())
    for key in ("vehicles", "estimator", "control", "time", "schema_version"):
        assert manifest[key] == original[key]
    assert manifest["scenario_id"] == "editor_test"
    assert manifest["field"]["truth_rho"] == original["field"]["truth_rho"]
    assert original["map"]["obstacles"]["circles"] != manifest["map"]["obstacles"]["circles"]


def test_saved_scenario_validates_for_every_role(tmp_path):
    manifest = editor.apply_edits(base(), edits())
    assert editor.check(manifest)["errors"] == []
    path = editor.save(manifest, tmp_path)
    assert path.name == "editor_test.yaml"
    saved = yaml.safe_load(path.read_text())
    assert saved == manifest
    validate(saved, "laptop")
    for vehicle in saved["vehicles"]:
        validate(saved, "drone", vehicle["id"])
    with pytest.raises(FileExistsError):
        editor.save(manifest, tmp_path)


@pytest.mark.parametrize(
    "bad",
    [
        dict(scenario_id="../escape"),
        dict(scenario_id=""),
        dict(scenario_id=base()["scenario_id"]),
        dict(components=[]),
        dict(obstacles=[dict(north=30.0, east=5.0, radius=-1.0)]),
        dict(components=[dict(north=1.0, east=1.0, sigma=0.0, amplitude=1.0)]),
        dict(obstacles=[dict(north=float("nan"), east=5.0, radius=1.0)]),
    ],
)
def test_invalid_edits_are_rejected(bad):
    with pytest.raises(ValueError):
        editor.apply_edits(base(), edits(**bad))


def test_obstacle_outside_geofence_is_an_error():
    manifest = editor.apply_edits(base(), edits(obstacles=[dict(north=200.0, east=5.0, radius=1.0)]))
    assert any("outside" in e for e in editor.check(manifest)["errors"])


def test_obstacle_on_ground_drone_is_an_error_but_not_on_aerial():
    manifest = editor.apply_edits(base(), edits(obstacles=[dict(north=20.0, east=20.0, radius=2.0)]))
    clearance = manifest["control"]["obstacle_cbf"]["clearance_m"]
    near = 20.0 + 2.0 + 0.5 * clearance
    ground = [dict(id="uav_1", role="ground", north=near, east=20.0, valid=True)]
    aerial = [dict(id="uav_3", role="aerial", north=near, east=20.0, valid=True)]
    assert any("uav_1" in e for e in editor.check(manifest, ground)["errors"])
    assert editor.check(manifest, aerial)["errors"] == []
    stale = [dict(ground[0], valid=False)]
    assert editor.check(manifest, stale)["errors"] == []


def heartbeat(lat, lon, x, y, *, stamp=100.0, state="IDLE", landed=True):
    return dict(x=x, y=y, lat=lat, lon=lon, stamp=stamp, state=state, armed=not landed,
                landed=landed, local_valid=True, global_valid=True, failsafe=False)


def test_heartbeat_positions_match_preview_ground_frame():
    manifest = base()
    beats = {
        "uav_1": heartbeat(44.0, 10.0, 1.0, 2.0),
        "uav_2": heartbeat(44.0001, 10.0, 0.5, -1.0),
        "uav_3": heartbeat(44.0, 10.0002, 3.0, 0.0),
    }
    drones = {d["id"]: d for d in editor.heartbeat_positions(manifest, beats, now=100.5)}
    agents = {
        vid: dict(pose_source="ground_telemetry", geodetic=[b["lat"], b["lon"], 0.0],
                  pose=dict(position=[b["x"], b["y"]]))
        for vid, b in beats.items()
    }
    expected, _ = ground_frame(agents, manifest)
    for vid in beats:
        assert drones[vid]["valid"]
        assert [drones[vid]["north"], drones[vid]["east"]] == pytest.approx(
            expected[vid]["pose"]["position"]
        )
    offset = geodetic_to_local_ne((44.0001, 10.0, 0.0), (44.0, 10.0, 0.0))
    assert drones["uav_2"]["north"] == pytest.approx(1.0 + offset[0])


def test_heartbeat_positions_flag_stale_missing_and_unanchored():
    manifest = base()
    beats = {"uav_2": heartbeat(44.0, 10.0, 0.0, 0.0)}
    drones = {d["id"]: d for d in editor.heartbeat_positions(manifest, beats, now=100.0)}
    assert not drones["uav_1"]["valid"] and drones["uav_1"]["status"] == "no heartbeat"
    assert not drones["uav_2"]["valid"] and "reference" in drones["uav_2"]["status"]
    beats = {"uav_1": heartbeat(44.0, 10.0, 0.0, 0.0, stamp=90.0)}
    drones = {d["id"]: d for d in editor.heartbeat_positions(manifest, beats, now=100.0)}
    assert not drones["uav_1"]["valid"] and "stale" in drones["uav_1"]["status"]


def test_http_server_preview_and_save_without_ros(tmp_path):
    from docker.scenario_editor_server import make_server
    server = make_server(BASE, tmp_path, host="127.0.0.1", port=0, drones=None)
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    url = f"http://127.0.0.1:{server.server_address[1]}"

    def call(path, payload=None):
        data = None if payload is None else json.dumps(payload).encode()
        request = urllib.request.Request(url + path, data=data, headers={"Content-Type": "application/json"})
        try:
            with urllib.request.urlopen(request, timeout=10) as response:
                return response.status, response.read()
        except urllib.error.HTTPError as exc:
            return exc.code, exc.read()

    try:
        status, page = call("/")
        assert status == 200 and b"<svg" in page and b"http://" not in page.replace(b"http://www.w3.org", b"")
        status, body = call("/api/state")
        state = json.loads(body)
        assert status == 200 and state["drones"] == [] and not state["ros"]
        status, body = call("/api/preview", edits())
        assert status == 200 and json.loads(body)["check"]["errors"] == []
        status, body = call("/api/save", edits())
        assert status == 200 and (tmp_path / "editor_test.yaml").exists()
        status, body = call("/api/save", edits())
        assert status == 409
        status, body = call("/api/preview", edits(scenario_id="../x"))
        assert status == 200 and any("scenario_id" in e for e in json.loads(body)["check"]["errors"])
        status, body = call("/api/save", edits(scenario_id="../x"))
        assert status == 400 and not list(tmp_path.parent.glob("x.yaml"))
        status, body = call("/api/preview", edits(obstacles=[dict(north=1, east=1, radius=-1)]))
        assert status == 400
        status, body = call("/api/load", dict(name="editor_test.yaml"))
        assert status == 200 and json.loads(body)["editor"]["scenario_id"] == "editor_test"
        status, body = call("/api/load", dict(name="../../etc/passwd"))
        assert status == 404
    finally:
        server.shutdown()
        server.server_close()
