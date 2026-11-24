"""Explicit operator-requested MULLET takeoff, executed in a running agent."""
import argparse
import hashlib
import json
import math
from pathlib import Path


def takeoff_plan(manifest, vehicle):
    matches = [v for v in manifest['vehicles'] if v['id'] == vehicle]
    if len(matches) != 1:
        raise ValueError('vehicle must occur exactly once in mounted scenario')
    v = matches[0]
    altitude = float(v['altitude_m'])
    if not math.isfinite(altitude) or altitude <= 0:
        raise ValueError('takeoff altitude must be finite and positive')
    namespace = v['namespace']
    if not isinstance(namespace, str) or not namespace.startswith('/'):
        raise ValueError('expected absolute vehicle namespace')
    return dict(vehicle=vehicle, role=v['role'], endpoint=namespace.rstrip('/')+'/takeoff',
                altitude_m=altitude, use_current_yaw=True, yaw_rad=0.0)


def execute(plan):
    import rclpy
    from rclpy.action import ActionClient
    from action_msgs.msg import GoalStatus
    from mullet_interfaces.action import Takeoff
    rclpy.init()
    node = rclpy.create_node('mfgp_operator_takeoff_'+plan['vehicle'])
    client = ActionClient(node, Takeoff, plan['endpoint'])
    try:
        if not client.wait_for_server(timeout_sec=10):
            raise RuntimeError('takeoff action server unavailable')
        goal = Takeoff.Goal()
        goal.altitude_m = plan['altitude_m']
        goal.yaw_rad = 0.0
        goal.use_current_yaw = True
        def feedback(message):
            print(str(message.feedback), flush=True)
        future = client.send_goal_async(goal, feedback_callback=feedback)
        rclpy.spin_until_future_complete(node, future)
        handle = future.result()
        if not handle.accepted:
            raise RuntimeError('takeoff goal rejected')
        result_future = handle.get_result_async()
        rclpy.spin_until_future_complete(node, result_future)
        result = result_future.result()
        print(result.result.message, flush=True)
        if result.status != GoalStatus.STATUS_SUCCEEDED or not result.result.success:
            raise RuntimeError('takeoff did not succeed; remaining drones will not be started')
    finally:
        node.destroy_node()
        rclpy.shutdown()


def main(argv=None):
    from docker.deployment_settings import scenario_path
    import yaml
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--vehicle', required=True)
    parser.add_argument('--plan', action='store_true')
    parser.add_argument('--expected', help='Exact confirmed plan JSON; required to send a goal')
    args = parser.parse_args(argv)
    raw = Path(scenario_path()).read_bytes()
    plan = takeoff_plan(yaml.safe_load(raw), args.vehicle)
    plan['scenario_sha256'] = hashlib.sha256(raw).hexdigest()
    if args.plan:
        print(json.dumps(plan, sort_keys=True), flush=True)
        return
    if not args.expected or json.loads(args.expected) != plan:
        raise ValueError('mounted scenario differs from confirmed takeoff plan')
    execute(plan)


if __name__ == '__main__':
    main()
