"""Stage timings exposed by the central runtime for per-component cycle records."""

from pathlib import Path

import yaml

from docker.deployment_runtime import DeploymentRuntime


def _runtime(retention_policy=None):
    manifest = yaml.safe_load(Path("docker/scenarios/example_sitl.yaml").read_text())
    if retention_policy is not None:
        manifest["estimator"]["retention"] = {
            "max_total_samples": 200,
            "policy": retention_policy,
            "criterion": "high_information",
        }
    return DeploymentRuntime(manifest, grid_points=9)


def _request(service, vehicle, request_id, timestamp, position):
    return {
        "scenario_hash": service.scenario.scenario_hash,
        "vehicle_id": vehicle,
        "request_id": request_id,
        "timestamp": timestamp,
        "position": position,
        "heading": 0.0,
    }


def test_sample_reports_sensor_emulation_and_ingest():
    service = _runtime()
    assert service.last_sample_timing == {}
    service.sample(_request(service, "uav_3", "a", 1.0, [15.0, 15.0]))
    assert set(service.last_sample_timing) == {"sensor_emulation", "ingest"}
    assert all(v >= 0.0 for v in service.last_sample_timing.values())


def test_update_reports_fit_and_posterior_and_resets_each_call():
    service = _runtime()
    service.sample(_request(service, "uav_3", "a", 1.0, [15.0, 15.0]))
    estimator = service.estimator.estimator
    assert service.tick(1.0)["version"] == 1
    timing = dict(estimator.last_update_timing)
    assert {"gp_fit", "posterior"} <= set(timing)
    assert all(v >= 0.0 for v in timing.values())
    # A not-due call does not reach the estimator; an empty update reports nothing.
    estimator.update(5.0)
    assert estimator.last_update_timing == {}


def test_retention_filter_timed_when_enabled():
    service = _runtime("paper_epistemic")
    estimator = service.estimator.estimator
    assert estimator.settings.sample_filter.enabled
    service.sample(_request(service, "uav_3", "a", 1.0, [15.0, 15.0]))
    service.tick(1.0)
    assert "retention_filter" in estimator.last_update_timing
    assert "gp_fit" in estimator.last_update_timing
