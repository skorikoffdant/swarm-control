"""ROS transport, telemetry and local-controller process lifetime."""
import json
import os
import subprocess
import sys
import time
import uuid

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter

from .controllers import Reference, ZERO, error_for, MAX_FORMATION_ERROR
from .geometry import norm3, angle_delta
from .drone import RemoteDrone, COMMAND_TIMEOUT
from .formation import FormationManager, TRANSITION_ERROR
from .safety import SafetyMonitor
from .timing import periodic_ticks


class Fleet(Node):
    def __init__(self, args, config, metrics=None):
        super().__init__('universal_formation')
        self.set_parameters([Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.args = args
        self.config = config
        self.metrics = metrics
        self.worker_prefix = '/swarm_run_' + uuid.uuid4().hex
        self.workers = {}
        self.agents = {name: RemoteDrone(self, name) for name in config.names}
        self.formation = FormationManager(config.leaders, config.followers, config.origins)
        self.safety = SafetyMonitor(self.agents, config.min_separation, config.walls)
        self.prepared = []

    @property
    def leaders(self):
        return {name: self.agents[name] for name in self.formation.leaders}

    @property
    def followers(self):
        return {name: self.agents[name] for name in self.formation.followers}

    def running(self):
        return rclpy.ok()

    def spin(self, seconds=.01):
        # Attach once per callback batch. spin_once(node) would rebuild the
        # executor's wait set on every add/remove, even for queued messages.
        end = time.monotonic() + (seconds if seconds > 0 else 0.002)
        executor = rclpy.get_global_executor()
        added = executor.add_node(self)
        try:
            executor.spin_once(timeout_sec=min(seconds, 0.002))
            for _ in range(max(4, 4 * len(self.agents))):
                if time.monotonic() >= end:
                    break
                executor.spin_once(timeout_sec=0.0)
        finally:
            if added:
                executor.remove_node(self)
        if self.metrics:
            self.metrics.sample(self)

    def ticks(self, timeout=None):
        first = True
        for now in periodic_ticks(self.spin, rclpy.ok, timeout):
            self.safety.check()
            self.check_workers()
            if self.metrics:
                self.metrics.tick(now, first)
            first = False
            yield now

    def track(self, yaw_target=None, *, offsets=None, offset_rates=None, max_error=MAX_FORMATION_ERROR):
        references = {}
        for name, agent in self.followers.items():
            offset = self.formation.offsets[name]
            if offsets is not None:
                offset = offsets.get(name, offset)
            rate = ZERO if offset_rates is None else offset_rates.get(name, ZERO)
            references[name] = Reference.follow(self.formation.followers[name], offset, rate, yaw_target,
                                                agent.yaw_sign, max_error)
        return self.dispatch(references)

    def track_path(self, references):
        if set(references) != set(self.agents):
            raise RuntimeError('PATH references must include every drone')
        return self.dispatch({n: Reference.absolute(p, v, h, self.agents[n].yaw_sign, TRANSITION_ERROR)
                              for n, (p, v, h) in references.items()})

    def hold_leaders(self, anchors, course):
        self.dispatch({n: Reference.hold(anchors[n], course, a.yaw_sign)
                       for n, a in self.leaders.items()})

    def max_speed(self):
        return max(norm3(a.velocity) for a in self.agents.values())

    def follower_yaw_error(self):
        return max((abs(angle_delta(self.agents[self.formation.followers[n]].yaw, a.yaw))
                    for n, a in self.followers.items()), default=0.)

    def dispatch(self, references):
        # Check tracking error at the coordinator without
        # evaluating PD/FF here. A worker uses its own locally received state.
        errors = {n: error_for(ref, self.agents[n], self.agents) for n, ref in references.items()}
        for name, ref in references.items():
            self.agents[name].send_reference(ref)
        return errors

    def start_workers(self):
        try:
            for name in self.agents:
                command = [sys.executable, '-u', '-m', 'swarm_control.drone',
                           '--name', name, '--names', json.dumps(list(self.agents)),
                           '--prefix', self.worker_prefix, '--settings', json.dumps(vars(self.args)),
                           '--parent-pid', str(os.getpid())]
                # Terminal Ctrl+C belongs to the mission; workers remain alive
                # until handoff/cleanup. They also detect a lost parent process.
                self.workers[name] = subprocess.Popen(command, stdin=subprocess.DEVNULL,
                                                       start_new_session=True)
                print(f'Local controller {name}: PID {self.workers[name].pid}', flush=True)
            deadline = time.monotonic() + 35.
            while rclpy.ok() and time.monotonic() < deadline:
                self.spin(.03)
                for name, process in self.workers.items():
                    if process.poll() is not None:
                        raise RuntimeError(f'{name}: local controller exited ({process.returncode})')
                    if self.agents[name].status.get('fault'):
                        raise RuntimeError(f'{name}: {self.agents[name].status["fault"]}')
                if all(a.status.get('ready') and not a.status.get('enabled') and
                       time.monotonic() - a.status_at < 2. and a.command_pub.get_subscription_count() > 0 and
                       a.reference_pub.get_subscription_count() > 0 for a in self.agents.values()):
                    print('All local controllers ready (velocity output disabled).', flush=True)
                    return
            raise TimeoutError('Local controllers did not become ready; no takeoff attempted')
        except BaseException:
            self.close_workers()
            raise

    def check_workers(self):
        now = time.monotonic()
        for name, agent in self.agents.items():
            process = self.workers.get(name)
            if process is None or process.poll() is not None:
                raise RuntimeError(f'{name}: local controller not running')
            if now - agent.status_at > 2.:
                raise RuntimeError(f'{name}: local controller heartbeat lost')
            if agent.status.get('fault'):
                raise RuntimeError(f'{name}: local controller fault: {agent.status["fault"]}')
            if agent.pending:
                if now - agent.command_at > COMMAND_TIMEOUT:
                    raise TimeoutError(f'{name}: {agent.command_name} not acknowledged')
            elif agent.status.get('command_error'):
                raise RuntimeError(f'{name}: {agent.command_name}: {agent.status["command_error"]}')

    def wait_commands(self, agents):
        """Keep the last hover/follow references alive during AS2 handoffs."""
        agents = list(agents)
        for _ in self.ticks(COMMAND_TIMEOUT):
            if all(not agent.pending for agent in agents):
                return
            for agent in self.agents.values():
                if agent.speed_mode:
                    agent.send_reference(agent.last_reference or Reference.raw())
        raise TimeoutError('Native command acknowledgement timed out')

    def enable_speed(self, agents):
        agents = [agent for agent in agents if not agent.speed_mode]
        if not agents:
            return
        for agent in agents:
            agent.request('speed')
        self.wait_commands(agents)
        if not all(agent.speed_mode for agent in agents):
            raise RuntimeError('SPEED mode not confirmed')

    def close_workers(self):
        processes = list(self.workers.values())
        for p in processes:
            if p.poll() is None:
                p.terminate()
        deadline = time.monotonic() + 3.
        for p in processes:
            try:
                p.wait(timeout=max(0., deadline - time.monotonic()))
            except subprocess.TimeoutExpired:
                p.kill()
        for p in processes:
            p.wait(timeout=3.)
        self.workers.clear()
