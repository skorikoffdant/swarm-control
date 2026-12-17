"""ROS2 interfaces for a drone: coordinator proxy and independent local controller."""
import argparse
import json
import math
import os
import signal
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from types import SimpleNamespace

import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.parameter import Parameter
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped, TwistStamped
from std_msgs.msg import String
from as2_msgs.msg import YawMode
from as2_msgs.srv import SetControlMode

from .controllers import FOLLOW_HZ, Reference, LocalLoop
from .geometry import rotated, clamp, norm3, heading

class DroneTelemetry:
    def __init__(self, node, name):
        self.node = node
        self.name = name
        self.position = self.quat = self.velocity = None
        self.pose_at = self.vel_at = -math.inf
        self.pose_sub = node.create_subscription(PoseStamped, f'/{name}/self_localization/pose',
                                                 self.on_pose, qos_profile_sensor_data)
        self.twist_sub = node.create_subscription(TwistStamped, f'/{name}/self_localization/twist',
                                                  self.on_twist, qos_profile_sensor_data)

    @property
    def yaw(self):
        return heading(self.quat)

    def on_pose(self, msg):
        p, q = msg.pose.position, msg.pose.orientation
        pos, quat = (p.x, p.y, p.z), (q.x, q.y, q.z, q.w)
        if all(math.isfinite(v) for v in (*pos, *quat)) and norm3(quat) > 1e-6:
            self.position, self.quat = pos, quat
            self.pose_at = time.monotonic()

    def on_twist(self, msg):
        frame = msg.header.frame_id.strip('/')
        v = msg.twist.linear
        raw = (v.x, v.y, v.z)
        if frame == f'{self.name}/base_link':
            if self.quat is None:
                return
            world = rotated(self.quat, raw)
        elif frame in ('earth', f'{self.name}/odom'):
            world = raw
        else:
            self.node.get_logger().warn(f'{self.name}: unknown twist frame {frame}', throttle_duration_sec=5.)
            return
        if all(math.isfinite(v) for v in world):
            self.velocity, self.vel_at = world, time.monotonic()


# Copyright 2024 Universidad Politécnica de Madrid
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are met:
#
#    * Redistributions of source code must retain the above copyright
#      notice, this list of conditions and the following disclaimer.
#
#    * Redistributions in binary form must reproduce the above copyright
#      notice, this list of conditions and the following disclaimer in the
#      documentation and/or other materials provided with the distribution.
#
#    * Neither the name of the Universidad Politécnica de Madrid nor the names of its
#      contributors may be used to endorse or promote products derived from
#      this software without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
# AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
# IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
# ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
# LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
# CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
# SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
# INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
# CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
# ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.

def connect_aerostack(name):
    from typing import Optional

    from as2_msgs.msg import BehaviorStatus
    from as2_python_api.drone_interface import DroneInterface
    from as2_python_api.behavior_actions.behavior_handler import BehaviorHandler


    class AerostackInterface(DroneInterface):
        def __init__(self, namespace: str, verbose: bool = False,
                     use_sim_time: bool = False):
            super().__init__(namespace, verbose=verbose, use_sim_time=use_sim_time)
            self.current_behavior: Optional[BehaviorHandler] = None

        def do_behavior(self, behavior, *args) -> None:
            self.current_behavior = getattr(self, behavior)
            return self.current_behavior(*args)

        def goal_reached(self) -> bool:
            # IDLE is the AS2 behavior status, not a touchdown sensor.
            return (bool(self.current_behavior) and
                    self.current_behavior.status == BehaviorStatus.IDLE)

    return AerostackInterface(name, use_sim_time=True)

class LocalDrone(DroneTelemetry):
    def __init__(self, node, name):
        super().__init__(node, name)
        self.speed_mode = False
        self.reset_speed_history()
        self.publisher = node.create_publisher(TwistStamped, f'/{name}/motion_reference/twist', 10)

    def reset_speed_history(self):
        self.last_command, self.last_at = (0., 0., 0.), None
        self.last_yaw, self.last_yaw_at = 0., None

    def publish(self, v_world, yaw_rate, apply_slew=True):
        if not self.speed_mode or self.quat is None or self.publisher is None:
            raise RuntimeError(f'{self.name}: velocity command outside SPEED mode or missing pose')
        now = time.monotonic()
        args = self.node.args
        if apply_slew:
            dt = min(0.15, now - self.last_at) if self.last_at is not None else 1. / FOLLOW_HZ
            delta = tuple(v_world[i] - self.last_command[i] for i in range(3))
            d = norm3(delta)
            allowance = args.max_accel * max(dt, 1e-3)
            if d > allowance:
                v_world = tuple(self.last_command[i] + delta[i] * allowance / d for i in range(3))
            if self.last_yaw_at is not None:
                step = args.max_yaw_accel * min(0.15, max(.001, now - self.last_yaw_at))
                yaw_rate = clamp(yaw_rate, self.last_yaw - step, self.last_yaw + step)
        self.last_command, self.last_at = tuple(v_world), now
        self.last_yaw, self.last_yaw_at = yaw_rate, now
        body = rotated(self.quat, v_world, inverse=True)
        msg = TwistStamped()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.header.frame_id = f'{self.name}/base_link'
        msg.twist.linear.x, msg.twist.linear.y, msg.twist.linear.z = body
        msg.twist.angular.z = yaw_rate
        self.publisher.publish(msg)

class RemoteDrone(DroneTelemetry):
    """Coordinator-side telemetry and command proxy; never owns an AS2 client."""
    def __init__(self, node, name):
        super().__init__(node, name)
        self.yaw_sign = None
        prefix = f'{node.worker_prefix}/{name}'
        self.reference_pub = node.create_publisher(String, prefix + '/reference', 1)
        self.command_pub = node.create_publisher(String, prefix + '/command', 10)
        self.status_sub = node.create_subscription(String, prefix + '/status', self.on_status, 1)
        self.status_at = -math.inf
        self.status = {}
        self.command_id = 0
        self.command_at = 0.
        self.command_name = ''
        self.last_reference = None

    @property
    def pending(self):
        return self.status.get('command_id', 0) != self.command_id

    @property
    def speed_mode(self):
        return not self.pending and self.status.get('enabled', False)

    def goal_reached(self):
        return (not self.pending and not self.status.get('command_error') and
                self.status.get('behavior_done', False))

    def on_status(self, msg):
        try:
            status = json.loads(msg.data)
            if (not isinstance(status, dict) or type(status.get('ready')) is not bool or
                    type(status.get('enabled')) is not bool or type(status.get('command_id')) is not int or
                    type(status.get('behavior_done')) is not bool or
                    not isinstance(status.get('command_error'), str) or not isinstance(status.get('fault'), str)):
                raise ValueError('Malformed controller status')
            if status['command_id'] < self.status.get('command_id', 0):
                return
            self.status, self.status_at = status, time.monotonic()
        except (ValueError, TypeError) as exc:
            self.status = {'fault': f'Invalid worker status: {exc}'}
            self.status_at = time.monotonic()

    def request(self, action, *args):
        if self.pending:
            raise RuntimeError(f'{self.name}: previous command is still pending')
        msg = String()
        msg.data = json.dumps({'id': self.command_id + 1, 'action': action, 'args': args}, allow_nan=False)
        self.command_id += 1
        self.command_at = time.monotonic()
        self.command_name = action
        self.last_reference = None
        if self.node.metrics:
            self.node.metrics.clear_reference(self.name)
        self.command_pub.publish(msg)

    def send_reference(self, ref):
        if not self.speed_mode:
            raise RuntimeError(f'{self.name}: reference outside SPEED mode')
        msg = String()
        msg.data = ref.encode(time.monotonic_ns())
        self.reference_pub.publish(msg)
        self.last_reference = ref
        if self.node.metrics:
            self.node.metrics.reference(self.name, ref)

    def publish(self, v_world, yaw_rate, apply_slew=True):
        self.send_reference(Reference.raw(v_world, yaw_rate, apply_slew))

    def go_to(self, target, speed):
        self.request('go_to', *target, speed)
        if self.node.metrics:
            self.node.metrics.reference(self.name, tuple(target))


# AS2 calls may wait for a service or goal acceptance. Keep them out of the
# worker's ROS callback loop; only this worker can send actions to its drone.
COMMAND_TIMEOUT = 30.


def decode_command(text):
    command = json.loads(text)
    if not isinstance(command, dict):
        raise ValueError('Expected command object')
    identifier, action, args = command['id'], command['action'], command['args']
    counts = {'connect': 0, 'arm': 0, 'offboard': 0, 'speed': 0,
              'takeoff': 2, 'go_to': 4, 'land': 1}
    if type(identifier) is not int or identifier <= 0 or action not in counts:
        raise ValueError('Unknown command or invalid identifier')
    if (not isinstance(args, list) or len(args) != counts[action] or
            any(type(value) not in (int, float) or not math.isfinite(value) for value in args)):
        raise ValueError('Invalid command arguments')
    if action in ('takeoff', 'go_to', 'land') and args[-1] <= 0:
        raise ValueError('Speed must be positive')
    return identifier, action, args


class DroneControllerNode(Node):
    def __init__(self, name, names, prefix, args):
        super().__init__('swarm_controller_' + name, namespace=prefix)
        self.args = args
        self.set_parameters([Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        own = LocalDrone(self, name)
        peers = {n: (own if n == name else DroneTelemetry(self, n)) for n in names}
        self.loop = LocalLoop(own, peers, args)
        self.status_pub = self.create_publisher(String, f'{prefix}/{name}/status', 1)
        self.reference_sub = self.create_subscription(String, f'{prefix}/{name}/reference', self.on_reference, 1)
        self.command_sub = self.create_subscription(String, f'{prefix}/{name}/command', self.on_command, 10)
        self.mode_client = self.create_client(SetControlMode, f'/{name}/controller/set_control_mode')
        self.interface = None
        self.arm_attempted = False
        self.native_active = False
        self.behavior_done = False
        self.command_id = 0
        self.last_command_id = 0
        self.command_error = ''
        self.command_action = None
        self.command_future = None
        self.native_result = None
        self.native_result_at = None
        self.deferred_land = None
        self.native_executor = ThreadPoolExecutor(max_workers=1, thread_name_prefix='as2')
        self.reported_fault = ''
        self.metric_sink = self.control_metrics = None
        self.delivery_ms = None
        if getattr(args, 'metrics_dir', None):
            try:
                from .metrics import CsvSink, ControllerMetrics, CONTROL_FIELDS
                self.metric_stream = 'control_local_' + name
                self.rx_stream = 'reference_rx_' + name
                self.metric_sink = CsvSink(args.metrics_dir, {self.metric_stream: CONTROL_FIELDS,
                    self.rx_stream: ('monotonic_ns', 'drone', 'sent_ns', 'delivery_ms', 'reference_kind')})
                self.control_metrics = ControllerMetrics(self.metric_sink, self.metric_stream)
            except Exception as exc:
                print(f'{name}: metrics disabled: {exc}', flush=True)

    def on_reference(self, msg):
        if not self.loop.enabled or self.loop.fault:
            return
        try:
            stamp, ref = Reference.decode(msg.data)
            received = time.monotonic_ns()
            if self.loop.accept(stamp, ref, received):
                self.delivery_ms = (received - stamp) / 1e6
                if self.metric_sink:
                    self.metric_sink.emit(self.rx_stream, dict(monotonic_ns=received, drone=self.loop.actuator.name,
                        sent_ns=stamp, delivery_ms=self.delivery_ms, reference_kind=ref.kind))
        except (ValueError, KeyError, TypeError, RuntimeError) as exc:
            self.loop.fail(f'Invalid reference: {exc}')

    def on_command(self, msg):
        try:
            identifier, action, args = decode_command(msg.data)
        except (ValueError, TypeError, KeyError) as exc:
            self.loop.fail(f'Invalid command: {exc}')
            return
        if identifier <= self.last_command_id:
            return  # DDS duplicates must not launch another native behavior.
        if identifier != self.last_command_id + 1:
            self.loop.fail('Unexpected command sequence')
            return
        if self.command_future is not None or self.native_result is not None:
            # Cleanup may arrive just as the previous result is being collected.
            # Queue one landing request rather than overlap native AS2 calls.
            if action == 'land' and self.deferred_land is None:
                self.deferred_land = (identifier, action, args)
            elif self.deferred_land != (identifier, action, args):
                self.loop.fail('Overlapping native commands')
            return
        self.start_command(identifier, action, args)

    def start_command(self, identifier, action, args):
        self.last_command_id = identifier
        self.command_action = action
        self.command_error = ''
        self.behavior_done = False
        try:
            if self.loop.fault and action != 'land':
                raise RuntimeError(self.loop.fault)
            if action != 'connect' and self.interface is None:
                raise RuntimeError('AS2 not connected')
            if action != 'land' and self.native_active:
                raise RuntimeError('Previous native behavior is still active')
            # Disable velocity publication before handing the actuator to AS2.
            try:
                self.loop.gate(False, time.monotonic_ns())
            except Exception:
                if action != 'land' or self.loop.enabled:
                    raise
            self.delivery_ms = None
            if self.control_metrics:
                self.control_metrics.reset(self.loop.actuator.name)
            if action == 'speed':
                if not self.mode_client.service_is_ready():
                    raise RuntimeError('set_control_mode unavailable')
                req = SetControlMode.Request()
                req.control_mode.yaw_mode = 2
                req.control_mode.control_mode = 3
                req.control_mode.reference_frame = 2
                self.command_future = self.mode_client.call_async(req)
            else:
                self.command_future = self.native_executor.submit(self.execute_native, action, args)
        except Exception as exc:
            self.finish_command(str(exc))

    def execute_native(self, action, args):
        if action == 'connect':
            if self.interface is None:
                self.interface = connect_aerostack(self.loop.actuator.name)
            return True
        if action == 'arm':
            # Even a failed arm request may have reached the platform.
            self.arm_attempted = True
            return self.interface.arm()
        if action == 'offboard':
            return self.interface.offboard()
        if action == 'takeoff':
            return self.interface.do_behavior('takeoff', *args, False)
        if action == 'go_to':
            return self.interface.do_behavior('go_to', *args, YawMode.KEEP_YAW, None, 'earth', False)
        if action == 'land':
            if not self.arm_attempted:
                return True
            if self.interface.current_behavior is not None and not self.interface.goal_reached():
                if not self.interface.current_behavior.stop():
                    raise RuntimeError('Could not stop previous AS2 behavior before landing')
            return self.interface.do_behavior('land', *args, False)
        raise ValueError(f'Unsupported command {action}')

    def finish_command(self, error=''):
        self.command_id = self.last_command_id
        self.command_error = error
        self.command_future = None
        self.command_action = None
        self.publish_status()

    def poll_command(self):
        if self.command_future is not None and self.command_future.done():
            action = self.command_action
            try:
                result = self.command_future.result()
                if action == 'speed':
                    if result is None or not result.success:
                        raise RuntimeError('SPEED mode failed')
                    self.loop.gate(True, time.monotonic_ns())
                elif not result:
                    raise RuntimeError(f'AS2 {action} failed')
                if action in ('takeoff', 'go_to', 'land'):
                    self.native_active = action != 'land' or self.arm_attempted
                    self.behavior_done = not self.native_active
                self.finish_command()
            except Exception as exc:
                self.finish_command(str(exc))
        # IDLE is only a signal to retrieve the result; it is not success.
        if self.command_future is None and self.native_active and self.native_result is None:
            if self.interface.goal_reached():
                self.native_result = self.native_executor.submit(self.interface.current_behavior.wait_to_result)
                self.native_result_at = time.monotonic()
        if self.native_result is not None and self.native_result.done():
            try:
                if not self.native_result.result():
                    raise RuntimeError('AS2 behavior did not succeed')
                self.behavior_done = True
            except Exception as exc:
                self.command_error = str(exc)
            self.native_active = False
            self.native_result = None
            self.native_result_at = None
            self.publish_status()
        elif self.native_result is not None and time.monotonic() - self.native_result_at > COMMAND_TIMEOUT:
            self.loop.fail('AS2 result retrieval timed out')
        if self.deferred_land is not None and self.command_future is None and self.native_result is None:
            command, self.deferred_land = self.deferred_land, None
            self.start_command(*command)

    def publish_status(self):
        if self.loop.fault and self.loop.fault != self.reported_fault:
            self.get_logger().error(self.loop.fault)
            self.reported_fault = self.loop.fault
        msg = String()
        msg.data = json.dumps({'ready': self.loop.ready(time.monotonic_ns()),
                               'enabled': self.loop.enabled, 'fault': self.loop.fault,
                               'command_id': self.command_id, 'command_error': self.command_error,
                               'behavior_done': self.behavior_done})
        self.status_pub.publish(msg)

    def run(self, parent_pid, stopping):
        self.get_logger().info('Local controller started; waiting for references')
        next_tick = next_status = 0.
        while not stopping() and rclpy.ok() and os.getppid() == parent_pid:
            # Bound callback processing to leave time for the local control loop.
            rclpy.spin_once(self, timeout_sec=.002)
            for _ in range(max(4, 4 * len(self.loop.peers))):
                if time.monotonic() >= next_tick:
                    break
                rclpy.spin_once(self, timeout_sec=0.)
            self.poll_command()
            now = time.monotonic()
            if now >= next_tick:
                if self.control_metrics and self.loop.enabled:
                    own = self.loop.actuator
                    before = own.last_at
                    self.loop.tick(time.monotonic_ns())
                    finished = time.monotonic()
                    self.control_metrics.record(own, self.loop.peers, self.loop.reference, now, finished,
                                                enabled=self.loop.enabled, published=own.last_at != before,
                                                stamp_ns=self.loop.stamp, delivery_ms=self.delivery_ms, fault=self.loop.fault)
                else:
                    self.loop.tick(time.monotonic_ns())
                next_tick = now + 1. / FOLLOW_HZ
            if now >= next_status:
                self.publish_status()
                next_status = now + .2


    def close(self):
        try:
            if rclpy.ok():
                self.loop.gate(False, time.monotonic_ns())
        finally:
            try:
                # No shutdown of the AS2 interface while its call is still running.
                busy = ((self.command_future is not None and not self.command_future.done()) or
                        (self.native_result is not None and not self.native_result.done()))
                self.native_executor.shutdown(wait=False, cancel_futures=True)
                if self.interface is not None and not busy:
                    self.interface.shutdown()
                elif busy:
                    print('Native AS2 call still pending at worker shutdown', flush=True)
            except Exception as exc:
                print(f'AS2 shutdown warning: {exc}', flush=True)
            try:
                if self.metric_sink:
                    self.metric_sink.close()
                    path = Path(self.args.metrics_dir) / f'worker_metrics_{self.loop.actuator.name}.json'
                    try:
                        path.write_text(json.dumps({
                            'dropped_rows': self.metric_sink.dropped,
                            'error': self.metric_sink.error,
                        }))
                    except OSError as exc:
                        print(f'Worker metrics status warning: {exc}', flush=True)
            finally:
                self.destroy_node()


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--name', required=True)
    p.add_argument('--names', required=True)
    p.add_argument('--prefix', required=True)
    p.add_argument('--settings', required=True)
    p.add_argument('--parent-pid', type=int, required=True)
    args = p.parse_args(argv)
    names = json.loads(args.names)
    settings = SimpleNamespace(**json.loads(args.settings))
    if args.name not in names:
        p.error('Unknown drone name')
    # Popen.terminate() sends SIGTERM. Let the loop leave spin_once before
    # destroying the ROS context, otherwise the executor can lose its wait set.
    stop_requested = False

    def request_stop(_signum, _frame):
        nonlocal stop_requested
        stop_requested = True

    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    previous_term = signal.signal(signal.SIGTERM, request_stop)
    previous_int = signal.signal(signal.SIGINT, request_stop)
    node = None
    try:
        node = DroneControllerNode(args.name, names, args.prefix, settings)
        node.run(args.parent_pid, lambda: stop_requested)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            if node is not None:
                node.close()
        finally:
            try:
                if rclpy.ok():
                    rclpy.shutdown(uninstall_handlers=False)
            finally:
                signal.signal(signal.SIGTERM, previous_term)
                signal.signal(signal.SIGINT, previous_int)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
