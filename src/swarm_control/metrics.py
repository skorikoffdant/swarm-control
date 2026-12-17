"""Best-effort experiment recording. No ROS imports or changes to control laws.

All processes use the same host monotonic clock. CSV writes and resource probes
run off the control thread. A full queue drops rows rather than blocking flight.
"""
import csv
import json
import math
import os
import queue
import shutil
import subprocess
import threading
import time
from datetime import datetime, timezone
from pathlib import Path
from itertools import combinations
from .controllers import FOLLOW_HZ, fresh
from .geometry import angle_delta
from .safety import wall_distance

VEC = ('x', 'y', 'z')
STATE_FIELDS = ('monotonic_ns', 'sim_s', 'phase', 'waypoint', 'drone', 'role', 'leader',
                'reference_kind', 'pose_age_ms', 'twist_age_ms', 'telemetry_fresh', 'yaw_rad', 'ref_yaw_rad', 'yaw_error_rad',
                'error_m', 'nearest_drone_m', 'wall_m', 'reference_age_ms') + tuple(
                    f'{p}_{axis}' for p in ('pos', 'vel', 'ref_pos', 'ref_vel', 'error') for axis in VEC)
CONTROL_FIELDS = ('monotonic_ns', 'drone', 'reference_kind', 'enabled', 'published', 'period_ms',
                  'execution_ms', 'publication_period_ms', 'reference_age_ms', 'delivery_ms', 'fault', 'pose_age_ms',
                  'twist_age_ms', 'telemetry_fresh', 'leader_pose_age_ms', 'leader_twist_age_ms', 'yaw_rad', 'ref_yaw_rad',
                  'yaw_error_rad', 'error_m', 'cmd_yaw_rate') + tuple(
                    f'{p}_{axis}' for p in ('pos', 'vel', 'ref_pos', 'ref_vel', 'error', 'cmd_vel') for axis in VEC)
PHASE_FIELDS = ('monotonic_ns', 'phase', 'waypoint')
TICK_FIELDS = ('monotonic_ns', 'phase', 'waypoint', 'period_ms')
RESOURCE_FIELDS = ('monotonic_ns', 'cpu_host_pct', 'ram_host_used_mib', 'ram_host_total_mib',
                   'ram_cgroup_mib', 'gpu_index', 'gpu_pct', 'gpu_used_mib', 'gpu_total_mib')
CLOCK_FIELDS = ('monotonic_ns', 'sim_s', 'rtf')


def vec(row, prefix, values):
    if values is not None:
        row.update(zip((f'{prefix}_{axis}' for axis in VEC), values))


def age_ms(now, stamp):
    return max(0., (now - stamp) * 1000.) if stamp is not None and math.isfinite(stamp) else None


def sample_reference(ref, own, peers):
    """Position/velocity/yaw references, not control commands. Native GoTo target
    is an endpoint, not the internal polynomial reference (unavailable here)."""
    if ref is None:
        return '', None, None, None
    if isinstance(ref, tuple):
        return 'native_goal', ref, None, None
    if ref.kind == 'follow':
        parent = peers.get(ref.leader)
        if parent is None or parent.position is None:
            return ref.kind, None, None, None
        p = tuple(a + b for a, b in zip(parent.position, ref.offset))
        v = tuple(a + b for a, b in zip(parent.velocity, ref.offset_rate)) if parent.velocity is not None else None
        yaw = (parent.yaw if parent.quat is not None else None) if ref.yaw is None else ref.yaw
        return ref.kind, p, v, yaw
    if ref.kind in ('absolute', 'hold'):
        return ref.kind, ref.position, ref.velocity, ref.yaw
    return ref.kind, None, ref.velocity, None


def tracking_row(own, ref, peers, now):
    kind, p, v, yaw = sample_reference(ref, own, peers)
    row = {'reference_kind': kind, 'pose_age_ms': age_ms(now, own.pose_at),
           'twist_age_ms': age_ms(now, own.vel_at)}
    telemetry_fresh = fresh(own, now)
    if kind == 'follow':
        parent = peers.get(ref.leader)
        telemetry_fresh = telemetry_fresh and parent is not None and fresh(parent, now)
    row['telemetry_fresh'] = int(telemetry_fresh)
    actual_yaw = own.yaw if own.quat is not None else None
    row.update(yaw_rad=actual_yaw, ref_yaw_rad=yaw)
    if telemetry_fresh and yaw is not None and actual_yaw is not None:
        row['yaw_error_rad'] = angle_delta(yaw, actual_yaw)
    vec(row, 'pos', own.position)
    vec(row, 'vel', own.velocity)
    vec(row, 'ref_pos', p)
    vec(row, 'ref_vel', v)
    # Native GoTo endpoint is deliberately NOT a tracking error.
    if telemetry_fresh and p is not None and kind != 'native_goal':
        e = tuple(a - b for a, b in zip(p, own.position))
        vec(row, 'error', e)
        row['error_m'] = math.sqrt(sum(x * x for x in e))
    return row


class CsvSink:
    def __init__(self, directory, schemas, max_queue=8192):
        self.directory = Path(directory)
        self.directory.mkdir(parents=True, exist_ok=True)
        self.schemas = schemas
        self.queue = queue.Queue(maxsize=max_queue)
        self.dropped = 0
        self.error = None
        self.closed = False
        self.thread = threading.Thread(target=self._write, daemon=True)
        self.thread.start()

    def emit(self, stream, row):
        if self.closed or self.error:
            return
        try:
            self.queue.put_nowait((stream, row))
        except queue.Full:
            self.dropped += 1

    def _write(self):
        files = {}
        try:
            writers = {}
            for name, fields in self.schemas.items():
                files[name] = (self.directory / (name + '.csv')).open('w', newline='')
                writers[name] = csv.DictWriter(files[name], fields, extrasaction='ignore')
                writers[name].writeheader()
            last_flush = time.monotonic()
            while True:
                item = self.queue.get()
                if item is None:
                    break
                stream, row = item
                writers[stream].writerow(row)
                if time.monotonic() - last_flush >= 1.:
                    for f in files.values():
                        f.flush()
                    last_flush = time.monotonic()
        except Exception as exc:
            self.error = str(exc)
        finally:
            for f in files.values():
                try:
                    f.close()
                except OSError as exc:
                    self.error = str(exc)

    def close(self):
        if self.closed:
            return
        self.closed = True
        if self.thread.is_alive():
            try:
                self.queue.put(None, timeout=2.)
            except queue.Full:
                self.error = 'CSV queue did not drain'
            self.thread.join(timeout=5.)
        if self.thread.is_alive():
            self.error = 'CSV writer did not finish'
        if self.error or self.dropped:
            print(f'Metrics warning ({self.directory}): dropped={self.dropped}, error={self.error}', flush=True)


def cpu_counters():
    try:
        fields = Path('/proc/stat').read_text().splitlines()[0].split()[1:9]
        v = list(map(int, fields))
        return sum(v), v[3] + v[4]
    except (OSError, ValueError, IndexError):
        return None


def resource_row(previous):
    now = time.monotonic_ns()
    current = cpu_counters()
    row = {'monotonic_ns': now}
    if previous and current and current[0] > previous[0]:
        row['cpu_host_pct'] = 100. * (1. - (current[1] - previous[1]) / (current[0] - previous[0]))
    try:
        data = {k: int(v.split()[0]) for k, v in (line.split(':', 1) for line in Path('/proc/meminfo').read_text().splitlines())}
        row['ram_host_total_mib'] = data['MemTotal'] / 1024.
        row['ram_host_used_mib'] = (data['MemTotal'] - data['MemAvailable']) / 1024.
    except (OSError, ValueError, KeyError, IndexError):
        pass
    for path in ('/sys/fs/cgroup/memory.current', '/sys/fs/cgroup/memory/memory.usage_in_bytes'):
        try:
            row['ram_cgroup_mib'] = int(Path(path).read_text()) / 1048576.
            break
        except (OSError, ValueError):
            pass
    gpus = []
    try:
        result = subprocess.run(['nvidia-smi', '--query-gpu=index,utilization.gpu,memory.used,memory.total',
                                 '--format=csv,noheader,nounits'], capture_output=True, text=True, timeout=1.5, check=True)
        for values in csv.reader(result.stdout.splitlines()):
            if len(values) == 4:
                gpu = {'gpu_index': values[0].strip()}
                for key, val in zip(('gpu_pct', 'gpu_used_mib', 'gpu_total_mib'), values[1:]):
                    try:
                        gpu[key] = float(val)
                    except ValueError:
                        pass
                gpus.append({**row, **gpu})
    except (OSError, subprocess.SubprocessError):
        pass
    return current, gpus or [row]


class ControllerMetrics:
    """Central dispatch or local worker tick; identical schema for both."""
    def __init__(self, sink, stream):
        self.sink, self.stream = sink, stream
        self.last = {}
        self.last_publish = {}

    def record(self, own, peers, ref, started, finished, *, enabled=True, published=True,
               stamp_ns=None, delivery_ms=None, fault=''):
        try:
            ns = int(started * 1e9)
            row = tracking_row(own, ref, peers, started)
            # Unexecuted/watchdog references are not valid tracking samples.
            if not enabled or fault or (stamp_ns is not None and ns - stamp_ns > 500_000_000):
                row.pop('error_m', None)
                row.pop('yaw_error_rad', None)
                for axis in VEC:
                    row.pop('error_' + axis, None)
            last = self.last.get(own.name)
            self.last[own.name] = started if enabled else None
            row.update(monotonic_ns=ns, drone=own.name, enabled=int(enabled), published=int(published),
                       period_ms=(started - last) * 1000. if last is not None and enabled else None,
                       execution_ms=(finished - started) * 1000., fault=fault, delivery_ms=delivery_ms,
                       reference_age_ms=max(0., (ns - stamp_ns) / 1e6) if stamp_ns else None)
            if ref is not None and getattr(ref, 'kind', None) == 'follow' and ref.leader in peers:
                parent = peers[ref.leader]
                row.update(leader_pose_age_ms=age_ms(started, parent.pose_at), leader_twist_age_ms=age_ms(started, parent.vel_at))
            if published:
                last_publish = self.last_publish.get(own.name)
                publish_at = getattr(own, 'last_at', None)
                if publish_at is not None:
                    if last_publish is not None:
                        row['publication_period_ms'] = (publish_at - last_publish) * 1000.
                    self.last_publish[own.name] = publish_at
                vec(row, 'cmd_vel', own.last_command)
                row['cmd_yaw_rate'] = own.last_yaw
            self.sink.emit(self.stream, row)
        except Exception as exc:
            self.sink.error = f'controller sampling: {exc}'

    def reset(self, name):
        self.last.pop(name, None)
        self.last_publish.pop(name, None)


class MissionMetrics:
    def __init__(self, args, cfg):
        requested = getattr(args, 'metrics_dir', None) or os.environ.get('SWARM_LOG_DIR')
        directory = Path(requested) if requested else Path('logs') / ('metrics-' + datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ') + '-' + str(os.getpid()))
        self.directory = directory.resolve()
        self.directory.mkdir(parents=True, exist_ok=True)
        # Avoid mixing independent runs in a user-supplied directory.
        if (self.directory / 'metrics_metadata.json').exists():
            raise FileExistsError(f'Metrics directory already contains a run: {self.directory}')
        args.metrics_dir = str(self.directory)
        self.start_ns = time.monotonic_ns()
        self.meta = {'version': '0.12.3', 'backend': 'distributed', 'start_monotonic_ns': self.start_ns,
                     'utc': datetime.now(timezone.utc).isoformat(), 'settings': vars(args).copy(),
                     'scenario': os.environ.get('SWARM_SCENARIO'), 'physical_walls': os.environ.get('SWARM_WALLS'),
                     'names': list(cfg.names), 'nominal_control_hz': FOLLOW_HZ, 'state_sample_hz': 10,
                     'clock': 'host monotonic; sim_s from ROS clock', 'walls': cfg.walls}
        for key in ('control', 'formation', 'world'):
            path = getattr(args, key, None)
            if path:
                shutil.copyfile(path, self.directory /f'input_{key}.yaml')
        self._metadata()
        streams = {'telemetry': STATE_FIELDS, 'phases': PHASE_FIELDS,
                   'coordinator_ticks': TICK_FIELDS, 'resources': RESOURCE_FIELDS,
                   'clock': CLOCK_FIELDS}
        self.sink = CsvSink(self.directory, streams)
        self.refs = {}
        self.phase = 'INITIALIZING'
        self.waypoint = ''
        self.next_sample = 0.
        self.last_tick = None
        self.last_clock = None
        self.stop_event = threading.Event()
        self.resource_thread = threading.Thread(target=self._resources, daemon=True)
        self.resource_thread.start()
        self.mark_phase('INITIALIZING')

    def _metadata(self):
        (self.directory / 'metrics_metadata.json').write_text(json.dumps(self.meta, indent=2, ensure_ascii=False) + '\n')

    def _resources(self):
        previous = cpu_counters()
        while not self.stop_event.wait(1.):
            try:
                previous, rows = resource_row(previous)
                for row in rows:
                    self.sink.emit('resources', row)
            except Exception as exc:
                print(f'Resource metrics warning: {exc}', flush=True)
                return

    def mark_phase(self, phase):
        self.phase = phase
        self.sink.emit('phases', {'monotonic_ns': time.monotonic_ns(), 'phase': self.phase, 'waypoint': self.waypoint})

    def mark_waypoint(self, waypoint):
        self.waypoint = waypoint

    def reference(self, name, ref):
        self.refs[name] = (ref, time.monotonic())

    def clear_reference(self, name):
        self.refs.pop(name, None)

    def tick(self, now, first=False):
        self.sink.emit('coordinator_ticks', {'monotonic_ns': int(now * 1e9), 'phase': self.phase, 'waypoint': self.waypoint,
                                           'period_ms': (now - self.last_tick) * 1000. if self.last_tick is not None and not first else None})
        self.last_tick = now

    def sample(self, group):
        now = time.monotonic()
        if now < self.next_sample:
            return
        self.next_sample = now + .1
        try:
            ns = int(now * 1e9)
            sim = group.get_clock().now().nanoseconds / 1e9
            if sim > 0 and (self.last_clock is None or now - self.last_clock[0] >= 1.):
                rtf = (sim - self.last_clock[1]) / (now - self.last_clock[0]) if self.last_clock and sim >= self.last_clock[1] else None
                self.sink.emit('clock', {'monotonic_ns': ns, 'sim_s': sim, 'rtf': rtf})
                self.last_clock = (now, sim)
            agents = group.agents
            known = {n: a for n, a in agents.items() if a.position is not None}
            distances = {n: [] for n in known}
            for a, b in combinations(known, 2):
                d = math.dist(known[a].position[:2], known[b].position[:2])
                distances[a].append(d)
                distances[b].append(d)
            for n, a in known.items():
                ref, stamp = self.refs.get(n, (None, None))
                # Discard stale active references. Native target remains until next mode/goal.
                if stamp is not None and not isinstance(ref, tuple) and now - stamp > .5:
                    ref = None
                row = tracking_row(a, ref, agents, now)
                row.update(monotonic_ns=ns, sim_s=sim if sim > 0 else None, phase=self.phase, waypoint=self.waypoint,
                           drone=n, role='leader' if n in group.leaders else 'follower',
                           leader=group.formation.followers.get(n, ''), reference_age_ms=age_ms(now, stamp),
                           nearest_drone_m=min(distances[n], default=None),
                           wall_m=min((wall_distance(a.position, w) for w in group.config.walls), default=None))
                self.sink.emit('telemetry', row)
        except Exception as exc:
            self.sink.error =f'coordinator sampling: {exc}'

    def close(self, result):
        end_ns = time.monotonic_ns()
        self.stop_event.set()
        self.resource_thread.join(timeout=3.)
        self.sink.close()
        self.meta.update(end_monotonic_ns=end_ns, exit_code=result,
                         dropped_rows=self.sink.dropped, recording_error=self.sink.error)
        self._metadata()
        print(f'Experiment data: {self.directory}', flush=True)
