"""Offline CSV summaries and SVG plots (standard library only)."""
import argparse
import bisect
import csv
import html
import json
import math
from collections import defaultdict
from pathlib import Path
from statistics import mean


def rows(path):
    if not path.exists():
        return []
    with path.open(newline='') as f:
        return [r for r in csv.DictReader(f) if r.get('monotonic_ns') and None not in r and all(v is not None for v in r.values())]


def number(row, key):
    try:
        v = float(row.get(key, ''))
        return v if math.isfinite(v) else None
    except (ValueError, TypeError):
        return None


def vals(data, key):
    return [v for r in data if (v := number(r, key)) is not None]


def percentile(data, p):
    if not data:
        return None
    s = sorted(data)
    i = (len(s) - 1) * p
    lo = math.floor(i)
    hi = math.ceil(i)
    return s[lo] + (s[hi] - s[lo]) * (i - lo)


def stat(data):
    if not data:
        return {'n': 0, 'mean': None, 'rms': None, 'p95': None, 'p99': None, 'min': None, 'max': None}
    return {'n': len(data), 'mean': mean(data), 'rms': math.sqrt(mean(v * v for v in data)),
            'p95': percentile(data, .95), 'p99': percentile(data, .99), 'min': min(data), 'max': max(data)}


def flatten(name, data):
    return {f'{name}_{k}': v for k, v in stat(data).items()}


def write_csv(path, data):
    keys = list(dict.fromkeys(k for r in data for k in r))
    with path.open('w', newline='') as f:
        if not keys:
            return
        w = csv.DictWriter(f, keys)
        w.writeheader()
        w.writerows(data)


def group_by(data, keys):
    groups = defaultdict(list)
    for r in data:
        groups[tuple(r.get(k, '') for k in keys)].append(r)
    return groups


def phase_intervals(phases, start, end):
    seq = sorted(phases, key=lambda r: int(r['monotonic_ns']))
    return [{'phase': r['phase'], 'waypoint': r.get('waypoint', ''),
             'start_s': (int(r['monotonic_ns']) - start) / 1e9,
             'end_s': ((int(seq[i + 1]['monotonic_ns']) if i + 1 < len(seq) else end) - start) / 1e9,
             'duration_s': max(0., ((int(seq[i + 1]['monotonic_ns']) if i + 1 < len(seq) else end) - int(r['monotonic_ns'])) / 1e9)}
            for i, r in enumerate(seq)]


def state_summary(data):
    result = {'samples': len(data)}
    for key in ('error_m', 'error_x', 'error_y', 'error_z', 'yaw_error_rad', 'nearest_drone_m', 'wall_m', 'pose_age_ms', 'twist_age_ms'):
        result.update(flatten(key, vals(data, key)))
    return result


def control_summary(data, hz=30.):
    data = [r for r in data if r.get('enabled') == '1']
    published = [r for r in data if r.get('published') == '1']
    periods = vals(data, 'period_ms')
    pubs = vals(published, 'publication_period_ms')
    result = {'ticks': len(data), 'published': len(published),
        'fault_ticks': sum(bool(r.get('fault')) for r in data),
        'tick_hz': 1000. / mean(periods) if periods and mean(periods) > 0 else None,
        'publication_hz': 1000. / mean(pubs) if pubs and mean(pubs) > 0 else None,
        'late_ticks': sum(v > 1.5 * 1000. / hz for v in periods),
        'late_tick_threshold_ms': 1.5 * 1000. / hz}
    for key in ('period_ms', 'execution_ms', 'publication_period_ms', 'reference_age_ms', 'delivery_ms', 'pose_age_ms', 'twist_age_ms',
                'leader_pose_age_ms', 'leader_twist_age_ms', 'error_m', 'error_x', 'error_y', 'error_z', 'yaw_error_rad'):
        result.update(flatten(key, vals(data, key)))
    return result


COLORS = ['#2563eb', '#d97706', '#16a34a', '#9333ea', '#0891b2', '#dc2626', '#64748b', '#be185d']


def render_plot(title, xlabel, ylabel, series, *, equal=False, walls=(), compact=False, time_bounds=None):
    # Each series is (label, points, color, dashed); None breaks a polyline.
    allpts = [p for _, points, _, _ in series for p in points if p is not None]
    allpts.extend([(w[0], w[1]) for w in walls])
    allpts.extend([(w[2], w[3]) for w in walls])
    if not allpts:
        return None
    xmin, xmax = min(p[0] for p in allpts), max(p[0] for p in allpts)
    ymin, ymax = min(p[1] for p in allpts), max(p[1] for p in allpts)
    dx = max(xmax - xmin, 1e-6)
    dy = max(ymax - ymin, 1e-6)
    xmin -= dx * .045
    xmax += dx * .045
    ymin -= dy * .08
    ymax += dy * .08
    width, height = 1000, max(650, 610 + 19 * math.ceil(len(series) / 4))
    left, top, pw, ph = 90, 70, 850, 460
    if compact:
        top, ph, height = 50, 230, 380
    if time_bounds is not None:
        xmin, xmax = time_bounds
    legend_y = top + ph + 60
    if equal:
        scale = min(pw / (xmax - xmin), ph / (ymax - ymin))
        cx = (xmin + xmax) / 2
        cy = (ymin + ymax) / 2
        xmin, xmax = cx - pw / scale / 2, cx + pw / scale / 2
        ymin, ymax = cy - ph / scale / 2, cy + ph / scale / 2
    def X(x):
        return left + (x - xmin) / (xmax - xmin) * pw
    def Y(y):
        return top + ph - (y - ymin) / (ymax - ymin) * ph
    esc = html.escape
    out = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}" viewBox="0 0 {width} {height}">',
         '<rect width="100%" height="100%" fill="white"/>',
         f'<text x="{width/2}" y="34" font-family="sans-serif" font-size="20" text-anchor="middle">{esc(title)}</text>']
    x_digits = max(0, min(12, 1 + math.ceil(-math.log10((xmax - xmin) / 5))))
    for i in range(6):
        x = xmin + (xmax - xmin) * i / 5
        y = ymin + (ymax - ymin) * i / 5
        x_label = f'{x:.{x_digits}f}' if time_bounds is not None else f'{x:.3g}'
        out.extend([f'<path d="M{X(x):.2f} {top}V{top+ph} M{left} {Y(y):.2f}H{left+pw}" stroke="#e2e8f0"/>',
                    f'<text x="{X(x):.2f}" y="{top+ph+20}" font-size="12" text-anchor="middle">{x_label}</text>',
                    f'<text x="{left-9}" y="{Y(y)+4:.2f}" font-size="12" text-anchor="end">{y:.3g}</text>'])
    for a, b, c, d in walls:
        out.append(f'<rect x="{X(a):.2f}" y="{Y(d):.2f}" width="{X(c)-X(a):.2f}" height="{Y(b)-Y(d):.2f}" fill="#9ca3af"/>')
    out.append(f'<rect x="{left}" y="{top}" width="{pw}" height="{ph}" fill="none" stroke="#64748b"/>')
    for idx, (label, points, color, dashed) in enumerate(series):
        # Preserve gaps and extrema in the full CSV. SVG only uses polylines.
        commands = []
        singletons = []
        segment_length = 0
        for pt in [*points, None]:
            if pt is None:
                if segment_length == 1:
                    singletons.append(last_point)
                segment_length = 0
                continue
            x, y = pt
            commands.append(f'{"M" if segment_length == 0 else "L"}{X(x):.2f},{Y(y):.2f}')
            segment_length += 1
            last_point = pt
        dash = ' stroke-dasharray="5 4"' if dashed else ''
        if commands:
            out.append(f'<path d="{" ".join(commands)}" stroke="{color}" stroke-width="1.5" fill="none"{dash}/>')
            for x, y in singletons:
                out.append(f'<circle cx="{X(x):.2f}" cy="{Y(y):.2f}" r="2" fill="{color}"/>')
        lx = left + idx % 4 * 210
        ly = legend_y + idx // 4 * 19
        out.append(f'<path d="M{lx} {ly-4}h22" stroke="{color}" stroke-width="2"{dash}/><text x="{lx+28}" y="{ly}" font-size="12">{esc(label)}</text>')
    out.extend([f'<text x="{left+pw/2}" y="{top+ph+38}" font-size="13" text-anchor="middle">{esc(xlabel)}</text>',
                f'<text x="22" y="{top+ph/2}" transform="rotate(-90 22 {top+ph/2})" font-size="13" text-anchor="middle">{esc(ylabel)}</text>', '</svg>'])
    return '\n'.join(out)


def plot(path, title, xlabel, ylabel, series, **kwargs):
    svg = render_plot(title, xlabel, ylabel, series, **kwargs)
    if svg is None:
        return False
    path.write_text(svg)
    return True


def points(data, xkey, ykey, start=None):
    result = []
    for r in data:
        x = number(r, xkey)
        y = number(r, ykey)
        result.append(((int(r[xkey]) - start) / 1e9 if start is not None else x, y) if x is not None and y is not None else None)
    return result



# Tracking curves use only executed, valid local references. Native GoTo goals
# are endpoints, not velocity/position setpoints for the internal AS2 controller.
TRACKING_KINDS = ('follow', 'absolute', 'hold')


def tracking_samples(data, start, window=None):
    """Keep a break at disabled/fault/stale samples and missing tick intervals."""
    previous = None
    for row in sorted(data, key=lambda r: int(r['monotonic_ns'])):
        timestamp = int(row['monotonic_ns'])
        t = (timestamp - start) / 1e9
        if window is not None and not window[0] <= t <= window[1]:
            continue
        age = number(row, 'reference_age_ms')
        valid = (row.get('reference_kind') in TRACKING_KINDS and
                 row.get('enabled') == '1' and row.get('published') == '1' and
                 row.get('telemetry_fresh') == '1' and not row.get('fault') and
                 (age is None or 0 <= age <= 500))
        if not valid or (previous is not None and timestamp - previous > 250_000_000):
            yield None
        if valid:
            yield t, row
            previous = timestamp
        else:
            previous = None


def tracking_points(samples, key):
    result = []
    for sample in samples:
        if sample is None:
            result.append(None)
            continue
        t, row = sample
        value = number(row, key)
        result.append((t, value) if value is not None else None)
    return result


def yaw_points(samples):
    """Unwrap measured yaw; put target on its nearest equivalent branch."""
    measured, reference = [], []
    previous_raw = previous_unwrapped = None
    for sample in samples:
        if sample is None:
            measured.append(None)
            reference.append(None)
            previous_raw = previous_unwrapped = None
            continue
        t, row = sample
        actual = number(row, 'yaw_rad')
        target = number(row, 'ref_yaw_rad')
        if actual is None:
            measured.append(None)
            reference.append(None)
            previous_raw = previous_unwrapped = None
            continue
        unwrapped = actual if previous_raw is None else previous_unwrapped + math.remainder(actual - previous_raw, math.tau)
        measured.append((t, math.degrees(unwrapped)))
        reference.append((t, math.degrees(unwrapped + math.remainder(target - actual, math.tau))) if target is not None else None)
        previous_raw, previous_unwrapped = actual, unwrapped
    return measured, reference


def plot_panels(path, title, panels, bounds):
    """Stack independent Y axes with the same mission-time X axis in one SVG."""
    rendered = []
    for heading, ylabel, series in panels:
        svg = render_plot(heading, 'Wall time [s]', ylabel, series,
                          compact=True, time_bounds=bounds)
        if svg is not None:
            rendered.append(svg)
    if not rendered:
        return
    height = 44 + 380 * len(rendered)
    out = [f'<svg xmlns="http://www.w3.org/2000/svg" width="1000" height="{height}" viewBox="0 0 1000 {height}">',
           '<rect width="100%" height="100%" fill="white"/>',
           f'<text x="500" y="29" font-family="sans-serif" font-size="20" text-anchor="middle">{html.escape(title)}</text>']
    for i, svg in enumerate(rendered):
        out.append(svg.replace('<svg ', f'<svg x="0" y="{44 + 380 * i}" ', 1))
    out.append('</svg>')
    path.write_text('\n'.join(out))


def plot_tracking(plots, by_control, start, end, window=None):
    bounds = window or (0., max((end - start) / 1e9, .001))
    signed_errors = {axis: [] for axis in 'xyz'}
    for i, ((name,), data) in enumerate(sorted(by_control.items())):
        samples = list(tracking_samples(data, start, window))
        velocity_panels, position_panels = [], []
        for axis in 'xyz':
            heading = f'{axis.upper()} (world frame)'
            velocity_panels.append((heading, 'Velocity [m/s]', [
                ('Reference', tracking_points(samples, 'ref_vel_' + axis), COLORS[6], True),
                ('Published command', tracking_points(samples, 'cmd_vel_' + axis), COLORS[1], False),
                ('Measured', tracking_points(samples, 'vel_' + axis), COLORS[0], False)]))
            position_panels.append((heading, 'Position [m]', [
                ('Reference', tracking_points(samples, 'ref_pos_' + axis), COLORS[6], True),
                ('Measured', tracking_points(samples, 'pos_' + axis), COLORS[0], False)]))
            signed_errors[axis].append((name, tracking_points(samples, 'error_' + axis), COLORS[i % len(COLORS)], False))
        plot_panels(plots / f'velocity_tracking_{name}.svg', f'{name}: velocity tracking', velocity_panels, bounds)
        plot_panels(plots / f'position_tracking_{name}.svg', f'{name}: position tracking', position_panels, bounds)
        measured, reference = yaw_points(samples)
        plot(plots / f'yaw_tracking_{name}.svg', f'{name}: heading tracking (unwrapped)',
             'Wall time [s]', 'Yaw [deg]', [('Reference', reference, COLORS[6], True),
                                          ('Measured', measured, COLORS[0], False)], time_bounds=bounds)
    panels = [(f'{axis.upper()} (reference minus measured)', 'Position error [m]', series + [
        ('Zero error', [ (bounds[0], 0.), (bounds[1], 0.) ], COLORS[6], True)])
              for axis, series in signed_errors.items()
              if any(p is not None for _, points_, _, _ in series for p in points_)]
    plot_panels(plots / 'position_error_signed.svg', 'Signed position errors', panels, bounds)


def generate_report(directory, tracking_window=None):
    root = Path(directory)
    meta = json.loads((root / 'metrics_metadata.json').read_text())
    start = int(meta['start_monotonic_ns'])
    end = int(meta.get('end_monotonic_ns', start))
    telemetry = rows(root / 'telemetry.csv')
    phases = rows(root / 'phases.csv')
    clock = rows(root / 'clock.csv')
    resources = rows(root / 'resources.csv')
    ticks = rows(root / 'coordinator_ticks.csv')
    control = []
    for f in sorted(root.glob('control_*.csv')):
        control.extend(rows(f))
    received = []
    for f in sorted(root.glob('reference_rx_*.csv')):
        received.extend(rows(f))
    phase_seq = sorted(phases, key=lambda r: int(r['monotonic_ns']))
    times = [int(r['monotonic_ns']) for r in phase_seq]
    for r in control:
        i = bisect.bisect_right(times, int(r['monotonic_ns'])) - 1
        r['phase'] = phase_seq[i]['phase'] if i >= 0 else 'INITIALIZING'
    if 'end_monotonic_ns' not in meta:
        end = max([start] + [int(r['monotonic_ns']) for r in telemetry + phases + control + clock + ticks])
    intervals = phase_intervals(phases, start, end)
    write_csv(root / 'phase_durations.csv', intervals)
    state_groups = group_by(telemetry, ('phase', 'drone', 'reference_kind'))
    write_csv(root / 'tracking_summary.csv', [dict(phase=k[0], drone=k[1], reference_kind=k[2], **state_summary(v)) for k, v in sorted(state_groups.items())])
    control_groups = group_by(control, ('phase', 'drone', 'reference_kind'))
    write_csv(root / 'controller_summary.csv', [dict(phase=k[0], drone=k[1], reference_kind=k[2], **control_summary(v, meta['nominal_control_hz'])) for k, v in sorted(control_groups.items()) if any(r['enabled'] == '1' for r in v)])
    by_drone = group_by(telemetry, ('drone',))
    by_control = group_by(control, ('drone',))
    durations = defaultdict(float)
    for r in intervals:
        durations[r['phase']] += r['duration_s']
    gpu_summary = {k[0]: {key: stat(vals(v, key)) for key in ('gpu_pct', 'gpu_used_mib')} for k, v in group_by(resources, ('gpu_index',)).items() if k[0]}
    # Host CPU/RAM may be repeated once per GPU. Deduplicate resource timestamps.
    host = list({r['monotonic_ns']: r for r in resources}.values())
    worker_status = {}
    for p in root.glob('worker_metrics_*.json'):
        try:
            worker_status[p.stem.removeprefix('worker_metrics_')] = json.loads(p.read_text())
        except (OSError, ValueError):
            pass
    summary = {'backend': meta['backend'], 'scenario': meta.get('scenario'), 'physical_walls': meta.get('physical_walls'),
             'exit_code': meta.get('exit_code'), 'duration_s': (end - start) / 1e9, 'phase_duration_s': dict(durations),
             'tracking': {k[0]: state_summary(v) for k, v in by_drone.items()},
             'controllers': {k[0]: control_summary(v, meta['nominal_control_hz']) for k, v in by_control.items()},
             'reference_delivery_by_drone': {k[0]: stat(vals(v, 'delivery_ms')) for k, v in group_by(received, ('drone',)).items()},
             'coordinator_period_ms': stat(vals(ticks, 'period_ms')), 'rtf': stat(vals(clock, 'rtf')),
             'host_resources': {key: stat(vals(host, key)) for key in ('cpu_host_pct', 'ram_host_used_mib', 'ram_cgroup_mib')},
             'gpu': gpu_summary, 'min_pair_m': min(vals(telemetry, 'nearest_drone_m'), default=None),
             'min_wall_m': min(vals(telemetry, 'wall_m'), default=None), 'worker_recording': worker_status,
             'dropped_rows': meta.get('dropped_rows'), 'recording_error': meta.get('recording_error'),
             'warnings': []}
    if meta.get('exit_code') is None:
        summary['warnings'].append('Run did not finalize; data may be incomplete.')
    if meta['backend'] == 'distributed' and set(worker_status) != set(meta['names']):
        summary['warnings'].append('Some workers lack final recording status; CSV may be incomplete.')
    if meta.get('recording_error') or meta.get('dropped_rows') or any(s.get('error') or s.get('dropped_rows') for s in worker_status.values()):
        summary['warnings'].append('Recording reported data loss; inspect metadata.')
    if not vals(clock, 'rtf'):
        summary['warnings'].append('No usable ROS-clock RTF samples.')
    if not gpu_summary:
        summary['warnings'].append('GPU counters unavailable.')
    (root / 'summary.json').write_text(json.dumps(summary, indent=2, ensure_ascii=False, allow_nan=False) + '\n')
    # Plots use shared monotonic timestamps and common XY scale.
    plots = root / 'plots'
    plots.mkdir(exist_ok=True)
    tracks = []
    errors = []
    timings = []
    ages = []
    speeds = []
    yaw_errors = []
    for i, (k, data) in enumerate(sorted(by_drone.items())):
        n = k[0]
        c = COLORS[i % len(COLORS)]
        data.sort(key=lambda r: int(r['monotonic_ns']))
        tracks.append((n + ' actual', points(data, 'pos_x', 'pos_y'), c, False))
        refs = [r if r['reference_kind'] in ('follow', 'absolute', 'hold') else {**r, 'ref_pos_x': '', 'ref_pos_y': ''} for r in data]
        tracks.append((n + ' reference', points(refs, 'ref_pos_x', 'ref_pos_y'), c, True))
        errors.append((n, points(data, 'monotonic_ns', 'error_m', start), c, False))
        yaw_errors.append((n, points(data, 'monotonic_ns', 'yaw_error_rad', start), c, False))
        speed_data = []
        for r in data:
            vv = [number(r, 'vel_' + a) for a in ('x', 'y', 'z')]
            speed_data.append({**r, 'speed': math.sqrt(sum(v * v for v in vv)) if all(v is not None for v in vv) else ''})
        speeds.append((n, points(speed_data, 'monotonic_ns', 'speed', start), c, False))
    for i, (k, data) in enumerate(sorted(by_control.items())):
        n = k[0]
        c = COLORS[i % len(COLORS)]
        data.sort(key=lambda r: int(r['monotonic_ns']))
        timings.append((n, points(data, 'monotonic_ns', 'period_ms', start), c, False))
        ages.append((n, points(data, 'monotonic_ns', 'delivery_ms', start), c, False))
    plot(plots / 'trajectory_xy.svg', 'XY trajectories (solid: measured; dashed: reference)', 'X [m]', 'Y [m]', tracks, equal=True, walls=meta.get('walls', []))
    plot(plots / 'tracking_error.svg', 'Tracking error (coordinator observations)', 'Wall time [s]', 'Error [m]', errors)
    plot(plots / 'yaw_error.svg', 'Wrapped heading error', 'Wall time [s]', 'Yaw error [rad]', yaw_errors)
    plot(plots / 'speed.svg', 'Measured speed', 'Wall time [s]', 'Speed [m/s]', speeds)
    plot(plots / 'control_period.svg', 'Controller intervals', 'Wall time [s]', 'Period [ms]', timings)
    plot(plots / 'reference_delivery.svg', 'Delivery delay of last accepted reference', 'Wall time [s]', 'Delay [ms]', ages)
    plot(plots / 'rtf.svg', 'ROS simulation clock / wall clock', 'Wall time [s]', 'RTF', [('RTF', points(clock, 'monotonic_ns', 'rtf', start), COLORS[0], False)])
    plot(plots / 'clearance.svg', 'Minimum sampled horizontal clearance', 'Wall time [s]', 'Distance [m]', [(label, points([dict(monotonic_ns=k, **{key: min(vals(v, key), default=None)}) for (k,), v in group_by(telemetry, ('monotonic_ns',)).items()], 'monotonic_ns', key, start), COLORS[i], False) for i, (label, key) in enumerate((('drone pair', 'nearest_drone_m'), ('configured wall', 'wall_m')))])
    plot(plots / 'cpu_gpu.svg', 'Host CPU and GPU load', 'Wall time [s]', 'Utilization [%]', [('CPU', points(host, 'monotonic_ns', 'cpu_host_pct', start), COLORS[0], False)] + [(f'GPU {k[0]}', points(v, 'monotonic_ns', 'gpu_pct', start), COLORS[(i + 1) % len(COLORS)], False) for i, (k, v) in enumerate(group_by(resources, ('gpu_index',)).items()) if k[0]])
    plot(plots / 'memory.svg', 'Host and cgroup memory', 'Wall time [s]', 'Memory [MiB]', [(key, points(host, 'monotonic_ns', key, start), COLORS[i], False) for i, key in enumerate(('ram_host_used_mib', 'ram_cgroup_mib'))])
    plot_tracking(plots, by_control, start, end)
    if tracking_window is not None:
        zoom = plots / f'tracking_{tracking_window[0]:g}_{tracking_window[1]:g}s'
        zoom.mkdir(exist_ok=True)
        plot_tracking(zoom, by_control, start, end, tracking_window)
        print(f'Tracking window: {zoom}', flush=True)
    print(f'Experiment report: {root / "summary.json"}', flush=True)
    return summary


def compare(a, b, out):
    sa, sb = [generate_report(x) for x in (a, b)]
    result = []
    for key in ('duration_s', 'min_pair_m', 'min_wall_m'):
        result.append({'metric': key, 'drone': '', 'run_a': sa[key], 'run_b': sb[key]})
    for key in ('mean', 'p99', 'min'):
        result.append({'metric': 'rtf_' + key, 'drone': '', 'run_a': sa['rtf'][key], 'run_b': sb['rtf'][key]})
    for n in sorted(set(sa['controllers']) | set(sb['controllers'])):
        for key in ('tick_hz', 'publication_hz', 'period_ms_p99', 'error_m_rms', 'error_m_max', 'pose_age_ms_p99'):
            result.append({'metric': key, 'drone': n, 'run_a': sa['controllers'].get(n, {}).get(key), 'run_b': sb['controllers'].get(n, {}).get(key)})
    for r in result:
        r['backend_a'] = sa['backend']
        r['backend_b'] = sb['backend']
    write_csv(Path(out), result)
    # Never imply comparability if parameters differ. The exact YAML copies are kept.
    differing = [name for name in ('input_world.yaml', 'input_formation.yaml', 'input_control.yaml') if not (Path(a) / name).exists() or not (Path(b) / name).exists() or (Path(a) / name).read_bytes() != (Path(b) / name).read_bytes()]
    ma, mb = [json.loads((Path(x) / 'metrics_metadata.json').read_text()) for x in (a, b)]
    ignored = {'backend', 'metrics_dir'}
    if {k: v for k, v in ma['settings'].items() if k not in ignored} != {k: v for k, v in mb['settings'].items() if k not in ignored}:
        differing.append('effective settings')
    if sa['physical_walls'] != sb['physical_walls']:
        differing.append('physical walls')
    if differing:
        print('Warning: runs differ or cannot be verified: ' + ', '.join(differing))
    print('Comparison is descriptive, not a controlled benchmark; compare phases and repeat runs.')
    return result


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('run')
    p.add_argument('--compare')
    p.add_argument('--output', default='comparison.csv')
    p.add_argument('--tracking-window', type=float, nargs=2, metavar=('START', 'END'),
                   help='Also plot local tracking over a wall-time interval in seconds')
    a = p.parse_args(argv)
    if a.tracking_window is not None:
        start, end = a.tracking_window
        if not (math.isfinite(start) and math.isfinite(end) and 0 <= start < end):
            p.error('--tracking-window requires 0 <= START < END (finite seconds)')
        if a.compare:
            p.error('--tracking-window applies to a single run')
    if a.compare:
        compare(a.run, a.compare, a.output)
    else:
        generate_report(a.run, a.tracking_window)

if __name__ == '__main__':
    main()
