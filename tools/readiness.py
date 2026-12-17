"""Read-only preflight: model presence, fresh ROS telemetry and required interfaces."""
import argparse
import re
import subprocess
import time
from pathlib import Path
import yaml


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--world', required=True)
    p.add_argument('--timeout', type=float, default=115)
    args = p.parse_args()
    names = [d['model_name'] for d in yaml.safe_load(Path(args.world).read_text())['drones']]
    import rclpy
    from rclpy.action.graph import get_action_names_and_types
    from rclpy.qos import qos_profile_sensor_data
    from geometry_msgs.msg import PoseStamped, TwistStamped
    rclpy.init()
    node = rclpy.create_node('swarm_readiness')
    last = {}
    subscriptions = []
    def callback(key):
        def receive(msg):
            last[key] = time.monotonic()
        return receive
    for name in names:
        for suffix, cls in [('pose', PoseStamped), ('twist', TwistStamped)]:
            key = f'/{name}/self_localization/{suffix}'
            subscriptions.append(node.create_subscription(cls, key, callback(key), qos_profile_sensor_data))
    deadline = time.monotonic() + args.timeout
    model_names = set()
    next_models = next_report = 0.
    try:
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.1)
            now = time.monotonic()
            if now >= next_models:
                try:
                    result = subprocess.run(['ign', 'model', '--list'], capture_output=True, text=True, timeout=4)
                    model_names = {n for n in names if result.returncode == 0 and re.search(r'(?<![\w/])' + re.escape(n) + r'(?![\w/])', result.stdout)}
                except subprocess.TimeoutExpired:
                    model_names = set()
                next_models = time.monotonic() + 2
            now = time.monotonic()
            actions = {n.lower() for n, _ in get_action_names_and_types(node)}
            services = {n for n, _ in node.get_service_names_and_types()}
            missing = []
            for n in names:
                if n not in model_names:
                    missing.append(f'{n}: model')
                for suffix in ('pose', 'twist'):
                    if now - last.get(f'/{n}/self_localization/{suffix}', -float('inf')) > 2:
                        missing.append(f'{n}: {suffix}')
                for variants in [('takeoffbehavior',), ('landbehavior',), ('gotobehavior', 'gotowaypointbehavior')]:
                    if not any(f'/{n}/{v}'.lower() in actions for v in variants):
                        missing.append(f'{n}: {variants[0]}')
                if f'/{n}/controller/set_control_mode' not in services:
                    missing.append(f'{n}: controller service')
            if not missing:
                print('All drone models, telemetry, motion actions and controller services are visible.', flush=True)
                return 0
            if now >= next_report:
                print('Waiting: ' + ', '.join(missing), flush=True)
                next_report = now + 5
        print('Readiness timed out. Inspect the launch logs; do not start a mission.', flush=True)
        return 1
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
