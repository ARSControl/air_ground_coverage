"""ROS 2 wrapper for the experimental central sensing and MFGP runtime.

This process publishes no vehicle commands and is not a flight controller.
"""

import argparse
import json
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
import yaml

from docker.cycle_timing import timed_callback
from docker.preview_services import install_central_snapshot
from docker.deployment_runtime import DeploymentRuntime
from docker.deployment_publication import CentralUpdateLoop
from docker.deployment_settings import DeploymentSettings, age_ok, scenario_path


class CentralNode(Node):
    def __init__(self, scenario_path):
        super().__init__("mfgp_central")
        with Path(scenario_path).open(encoding="utf-8") as stream:
            manifest = yaml.safe_load(stream)
            self.settings = DeploymentSettings.from_manifest(manifest)
            self.runtime = DeploymentRuntime(manifest)
        self.error_count = 0
        self.last_error = ""
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        latched = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.status_publisher = self.create_publisher(String, "/mfgp/status", latched)
        self.response_publisher = self.create_publisher(
            String, "/mfgp/sample_response", qos
        )
        self.target_publisher = self.create_publisher(
            String, "/mfgp/aerial_target", latched
        )
        self.updates = CentralUpdateLoop(
            self.runtime,
            clock=lambda: self.get_clock().now().nanoseconds * 1e-9,
            publish_target=self._publish_target,
            publish_status=self._status,
        )
        self.preview_service = install_central_snapshot(self)
        scenario_hash = self.runtime.scenario.scenario_hash
        self.timing_publisher = self.create_publisher(String, '/mfgp/cycle_timing', QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE))
        request_period = min(float(v["sensor"]["period_s"]) for v in manifest["vehicles"])
        on_request = timed_callback(self, self.timing_publisher, 'central', 'sample_request',
                                    request_period, self._on_request, scenario_hash)
        self._request_timer = on_request.timer
        self.create_subscription(String, "/mfgp/sample_request", on_request, qos)
        if self.runtime.estimator.reset_on_mission_start:
            self.create_subscription(String, "/mfgp/mission_lease",
                                     timed_callback(self, self.timing_publisher, 'central', 'lease',
                                                    0.1, self._on_lease, scenario_hash), latched)
        tick = timed_callback(self, self.timing_publisher, 'central',
                              'central_tick', 0.1, self._tick, scenario_hash)
        self._tick_timer = tick.timer
        self.create_timer(0.1, tick)
        self.create_timer(1.0, timed_callback(self, self.timing_publisher, 'central', 'status',
                                              1.0, self._status, scenario_hash))
        self._status()

    def _publish_target(self, value):
        if not self._tick_timer.active:
            self.target_publisher.publish(self._message(value))
            return
        with self._tick_timer.span("publish"):
            self.target_publisher.publish(self._message(value))

    @staticmethod
    def _message(value):
        msg = String()
        msg.data = json.dumps(value, separators=(",", ":"), allow_nan=False)
        return msg

    def _status(self):
        self.status_publisher.publish(
            self._message(
                {
                    "scenario_hash": self.runtime.scenario.scenario_hash,
                    "state": "sensing_only",
                    "flight_ready": False,
                    "timestamp": self.get_clock().now().nanoseconds * 1e-9,
                    "posterior_version": self.runtime.estimator.estimator.version,
                    "low_sample_count": self.runtime.estimator.estimator.low_sample_count,
                    "high_sample_count": self.runtime.estimator.estimator.high_sample_count,
                    "error_count": self.error_count,
                    "last_error": self.last_error,
                    "sample_filter": self.runtime.estimator.estimator.filter_diagnostics,
                    "update_timing": self.updates.diagnostics,
                    "mission_data": self.runtime.mission_data,
                }
            )
        )

    def _on_request(self, message):
        try:
            request = json.loads(message.data)
            now = self.get_clock().now().nanoseconds * 1e-9
            if not age_ok(now, float(request["timestamp"]), self.settings.observation_age,
                          self.settings.clock_skew):
                raise ValueError("sample request is stale or future")
            self.runtime.last_sample_timing = {}
            try:
                response = {"ok": True, **self.runtime.sample(request)}
            finally:
                for name, seconds in self.runtime.last_sample_timing.items():
                    self._request_timer.add(name, seconds)
        except (ValueError, TypeError, KeyError, json.JSONDecodeError) as exc:
            response = {"ok": False, "error": str(exc)}
            self.error_count += 1
            self.last_error = str(exc)
        with self._request_timer.span("publish"):
            self.response_publisher.publish(self._message(response))

    def _on_lease(self, message):
        try:
            lease = json.loads(message.data)
        except json.JSONDecodeError:
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.runtime.start_mission(lease, now):
            self.get_logger().info(
                f"Mission session {lease['session']} started: estimator data reset; "
                "keeping the previous target until the first mission update"
            )
            self._status()

    def _tick(self):
        estimator = self.runtime.estimator.estimator
        estimator.last_update_timing = {}
        pending = estimator.pending_count
        before = estimator.filter_diagnostics
        try:
            self.updates.tick()
        except (ValueError, RuntimeError) as exc:
            self.error_count += 1
            self.last_error = str(exc)
            self.get_logger().error(f"central update failed: {exc}")
            self._status()
        finally:
            for name, seconds in estimator.last_update_timing.items():
                self._tick_timer.add(name, seconds)
            if estimator.last_update_timing:
                # Workload of this update attempt: inputs and filter work done.
                after = estimator.filter_diagnostics
                self._tick_timer.count("pending", pending)
                self._tick_timer.count(
                    "retained", estimator.low_sample_count + estimator.high_sample_count)
                for key in ("received", "accepted_low", "accepted_high", "redundant",
                            "capacity_rejected", "replaced", "replacement_evaluations"):
                    delta = after[key] - before[key]
                    if delta >= 0:  # a data reset zeroes the cumulative counters
                        self._tick_timer.count(key, delta)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scenario", default=scenario_path())
    args = parser.parse_args()
    rclpy.init()
    node = CentralNode(args.scenario)
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
