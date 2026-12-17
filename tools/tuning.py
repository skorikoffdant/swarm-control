"""Resumable, unattended simulator experiments. Run on the Docker host."""
import argparse
import bisect
import csv
import fcntl
import hashlib
import json
import math
import os
from pathlib import Path
import re
import shutil
import signal
import subprocess
import tempfile
import time
import uuid

import yaml

ROOT = Path(__file__).resolve().parents[1]
LOG_ROOT = ROOT / 'logs' / 'dobora maksymalnych prędkości i optymalnych parametrów PD'
TEMPLATE = ROOT / 'config/missions/tuning.yaml'
CONTROL = ROOT / 'config/control.yaml'
WORLD = ROOT / 'simulation/worlds/compact.yaml'
SPEED_KEYS = ('flight', 'reshape', 'path_straight', 'path_turn', 'follower_limit')
PD_KEYS = ('kp', 'kd', 'max_accel', 'yaw_kp', 'max_yaw_rate', 'max_yaw_accel')
ACTIVE_PHASES = {'SETTLING', 'FLIGHT', 'ROLE_SWITCH', 'RECONFIGURING', 'PATH'}
TRANSITIONS = {'PATH', 'RECONFIGURING'}
# Preserve the live guards (0.8/0.45 m); use a stricter experimental margin.
LIMITS = {'pair': .90, 'wall': .60, 'transition_peak': .30, 'path_rms': .07}
DEFAULT_TIMEOUT = 900.
MAX_INFRA_FAILURES = 3
STAGES = ('baseline', 'flight', 'reshape', 'straight', 'turn', 'pd', 'yaw',
          'acceleration', 'follower_limit', 'speed_refine', 'confirm')


def atomic_text(path, data):
    temp = path.with_name(path.name + '.tmp')
    with temp.open('w') as stream:
        stream.write(data)
        stream.flush()
        os.fsync(stream.fileno())
    os.replace(temp, path)
    # Persist the rename as well as the file contents.
    fd = os.open(path.parent, os.O_DIRECTORY)
    try:
        os.fsync(fd)
    finally:
        os.close(fd)


def read_json(path):
    return json.loads(path.read_text())


def fingerprint():
    paths = [TEMPLATE, CONTROL, WORLD, ROOT / 'simulation/as2/pid.yaml',
             ROOT / 'simulation/as2/platform.yaml', ROOT / 'pyproject.toml']
    for folder, pattern in [('src/swarm_control', '*.py'), ('scripts', '*.sh'),
                            ('launch', '*.sh'), ('launch', '*.py'), ('tools', '*.py')]:
        paths.extend((ROOT / folder).rglob(pattern))
    digest = hashlib.sha256()
    for path in sorted(set(paths)):
        digest.update(str(path.relative_to(ROOT)).encode())
        digest.update(path.read_bytes())
    return digest.hexdigest()


def parameters(template, control):
    return {**{k: template['speeds'][k] for k in SPEED_KEYS},
            **{k: control[k] for k in PD_KEYS}}


def valid(p):
    # Do not silently benchmark a commanded turn speed clipped by run_path().
    return (p['path_turn'] <= min(p['path_straight'], .8 * p['max_yaw_rate'] + 1e-9)
            and p['path_straight'] <= .5 * p['follower_limit'] + 1e-9
            and p['follower_limit'] >= 1.4 * p['flight'])


def variants(stage, base):
    if stage == 'baseline':
        return [base]
    if stage == 'flight':
        changes = [{'flight': v} for v in (.4, .5, .65, .8)]
    elif stage == 'reshape':
        changes = [{'reshape': v} for v in (.45, .5, .6, .7)]
    elif stage == 'straight':
        changes = [{'path_straight': v} for v in (.4, .5, .6, .7)]
    elif stage == 'turn':
        changes = [{'path_turn': v} for v in (.25, .3, .4, .5, .6)]
    elif stage == 'pd':
        changes = [{'kp': kp, 'kd': kd} for kp in (1.2, 1.8, 2.4, 3.)
                   for kd in (.15, .35, .55)]
    elif stage == 'yaw':
        changes = [{'yaw_kp': kp, 'max_yaw_rate': rate, 'max_yaw_accel': accel}
                   for kp, rate, accel in ((1.4,.75,1.8), (1.8,.75,1.8),
                                           (1.4,1.,2.2), (1.8,1.2,2.6))]
    elif stage == 'acceleration':
        changes = [{'max_accel': v} for v in (1.8, 3., 3.5, 4.)]
    elif stage == 'follower_limit':
        changes = [{'follower_limit': v} for v in (1.6, 1.8, 2.)]
    elif stage == 'speed_refine':
        # The best PD may make previously unsuccessful speeds useful again.
        changes = [{'flight': v} for v in (.5,.65,.8)] + [
            {'reshape': v} for v in (.5,.6,.7)] + [
            {'path_straight': v, 'path_turn': t} for v,t in
            ((.5,.4),(.6,.4),(.6,.5),(.7,.5),(.7,.6),(.7,.7))]
    else:
        raise ValueError(stage)
    return [p for c in changes if valid(p := {**base, **c}) and p != base]


def safe_results(state):
    return [r for r in state['results'] if r['status'] == 'accepted' and r['stage'] != 'confirm']


def best_exploration(state):
    return min(safe_results(state), key=lambda r: r['motion_s'], default=None)


def next_stage(state, base):
    """Materialize the next batch before flying it, so resume cannot change it."""
    stage = STAGES[state['stage_index']]
    if stage == 'confirm':
        unique = {}
        for r in sorted(safe_results(state), key=lambda r: r['motion_s']):
            unique.setdefault(json.dumps(r['params'], sort_keys=True), r['params'])
        return [p for p in list(unique.values())[:3] for _ in range(3)]
    best = best_exploration(state)
    candidates = variants(stage, best['params'] if best else base)
    tested = {json.dumps(r['params'], sort_keys=True) for r in state['results']
              if r['status'] in ('accepted','rejected')}
    return [p for p in candidates if json.dumps(p, sort_keys=True) not in tested]


def confirmed(state):
    groups = {}
    for r in state['results']:
        if r['stage'] == 'confirm' and r['status'] in ('accepted','rejected'):
            groups.setdefault(json.dumps(r['params'], sort_keys=True), []).append(r)
    eligible = [rs for rs in groups.values() if len(rs) == 3 and all(r['status']=='accepted' for r in rs)]
    # Minimize average duration across successful repetitions, not the lucky minimum.
    return sorted(eligible, key=lambda rs: sum(r['motion_s'] for r in rs)/len(rs))


def csv_rows(path):
    with path.open(newline='') as stream:
        rows = list(csv.DictReader(stream))
    if any(None in row or any(value is None for value in row.values()) for row in rows):
        raise ValueError(f'Incomplete CSV row: {path.name}')
    return rows


def floats(rows, key):
    return [v for r in rows if r.get(key) not in ('', None)
            and math.isfinite(v := float(r[key]))]


def measurement_summary(directory, meta, trace):
    """Score finalized raw logs, independently of optional SVG/report generation."""
    from tools.report import phase_intervals
    start, end = int(meta['start_monotonic_ns']), int(meta['end_monotonic_ns'])
    if end <= start or not trace:
        raise ValueError('recording did not finalize')
    stamps = [int(row['monotonic_ns']) for row in trace]
    if stamps != sorted(stamps) or stamps[0] < start or stamps[-1] > end:
        raise ValueError('invalid phase timestamps')
    phases = {}
    for interval in phase_intervals(trace, start, end):
        phase = interval['phase']
        phases[phase] = phases.get(phase, 0.) + interval['duration_s']
    workers = {path.stem.removeprefix('worker_metrics_'): read_json(path)
               for path in directory.glob('worker_metrics_*.json')}
    return {**meta, 'phase_duration_s': phases, 'duration_s': (end - start) / 1e9,
            'worker_recording': workers}


def evaluate(directory, code):
    """Distinguish a bad flight from an invalid/missing measurement."""
    try:
        meta = read_json(directory/'metrics_metadata.json')
        trace = csv_rows(directory/'phases.csv')
        summary = measurement_summary(directory, meta, trace)
        phases = summary['phase_duration_s']
        if code != 0 or summary['exit_code'] != 0:
            if any(phases.get(p, 0) > 0 for p in ACTIVE_PHASES):
                return {'status': 'rejected', 'reason': f'flight exit code {code}/{summary["exit_code"]}'}
            return {'status': 'infrastructure', 'reason': 'failed before controlled flight'}
        names = set(meta['names'])
        if (summary['backend'] != 'distributed' or str(summary['physical_walls']) != '0'
                or set(summary['worker_recording']) != names or summary['dropped_rows'] != 0
                or summary['recording_error'] or any(s.get('error') or s.get('dropped_rows') != 0
                                                   for s in summary['worker_recording'].values())):
            raise ValueError('incomplete or unexpected recording')
        if not trace or trace[-1]['phase'] != 'COMPLETE' or any(phases.get(p,0) <= 0 for p in ACTIVE_PHASES):
            raise ValueError('mission did not complete all required phases')
        telemetry = csv_rows(directory/'telemetry.csv')
        if not telemetry or set(r['drone'] for r in telemetry) != names:
            raise ValueError('missing telemetry')
        airborne = [r for r in telemetry if r['phase'] in ACTIVE_PHASES | {'HOLD'}]
        if set(r['drone'] for r in airborne) != names or any(r['telemetry_fresh'] != '1' for r in airborne):
            raise ValueError('missing/stale telemetry in flight')
        pair, wall = floats(airborne,'nearest_drone_m'), floats(airborne,'wall_m')
        if len(pair) != len(airborne) or len(wall) != len(airborne):
            raise ValueError('missing clearance samples')
        # Also count valid observations during takeoff, landing and preparation.
        fresh_rows = [r for r in telemetry if r['telemetry_fresh'] == '1']
        pair, wall = floats(fresh_rows,'nearest_drone_m'), floats(fresh_rows,'wall_m')
        stamps = [int(r['monotonic_ns']) for r in trace]
        path_errors, transition_errors = [], []
        faults = 0
        for name in sorted(names):
            samples = csv_rows(directory/f'control_local_{name}.csv')
            seen = set()
            for r in samples:
                idx = bisect.bisect_right(stamps, int(r['monotonic_ns'])) - 1
                if idx < 0 or r['enabled'] != '1':
                    continue
                phase = trace[idx]['phase']
                if phase not in TRANSITIONS:
                    continue
                # Raw zero commands at a mode boundary are intentional, not PD samples.
                age = floats([r], 'reference_age_ms')
                bad = bool(r.get('fault')) or r['published'] != '1'
                if r['reference_kind'] == 'raw':
                    faults += int(bad)
                    continue
                if bad or not age or age[0] > 500. or r['telemetry_fresh'] != '1':
                    faults += 1
                    continue
                err = floats([r], 'error_m')
                if not err:
                    raise ValueError('missing active controller error')
                seen.add(phase)
                transition_errors.extend(err)
                if phase == 'PATH' and r['reference_kind'] == 'absolute':
                    seen.add('absolute_path')
                    path_errors.extend(err)
            if not {'absolute_path', 'RECONFIGURING'} <= seen:
                raise ValueError(f'missing PATH controller samples: {name}')
        if not path_errors or not transition_errors:
            raise ValueError('missing transition errors')
        result = {'motion_s': sum(phases[p] for p in ACTIVE_PHASES),
                  'total_s': summary['duration_s'], 'min_pair_m': min(pair),
                  'min_wall_m': min(wall), 'transition_peak_m': max(transition_errors),
                  'path_rms_m': math.sqrt(sum(x*x for x in path_errors)/len(path_errors)),
                  'transition_fault_ticks': faults}
        reasons = []
        for key, threshold, too_low in [('min_pair_m',LIMITS['pair'],True), ('min_wall_m',LIMITS['wall'],True),
                                        ('transition_peak_m',LIMITS['transition_peak'],False),
                                        ('path_rms_m',LIMITS['path_rms'],False)]:
            if (result[key] < threshold if too_low else result[key] > threshold):
                reasons.append(f'{key}={result[key]:.3f} vs {threshold:g}')
        if faults:
            reasons.append(f'{faults} fault ticks in PATH/reshape')
        return dict(result, status='rejected' if reasons else 'accepted', reason='; '.join(reasons))
    except (OSError, ValueError, KeyError, TypeError, IndexError) as exc:
        return {'status': 'infrastructure', 'reason': f'invalid measurement: {exc}'}


def export_csv(path, records):
    import io
    columns = list(dict.fromkeys(k for r in records for k in r))
    stream = io.StringIO()
    writer = csv.DictWriter(stream, columns)
    writer.writeheader()
    writer.writerows(records)
    atomic_text(path, stream.getvalue())


def save(session, state):
    atomic_text(session/'state.json', json.dumps(state, indent=2, ensure_ascii=False)+'\n')
    records = [{**{k:v for k,v in r.items() if k != 'params'}, **r['params']} for r in state['results']]
    columns = list(dict.fromkeys(k for r in records for k in r))
    if columns:
        export_csv(session/'results.csv', records)
    ranking = sorted((r for r in records if r['status'] == 'accepted'), key=lambda r:r['motion_s'])
    if ranking:
        export_csv(session/'ranking.csv', ranking)
    best = best_exploration(state)
    if best:
        atomic_text(session/'best_provisional.json', json.dumps(best, indent=2)+'\n')
    final = confirmed(state)
    if final:
        trials = final[0]
        winner = trials[0]['params']
        atomic_text(session/'best_confirmed.json', json.dumps({'params':winner, 'trials':trials,
                    'mean_motion_s':sum(r['motion_s'] for r in trials)/len(trials)},indent=2)+'\n')
        atomic_text(session/'best_speeds.yaml', yaml.safe_dump({'speeds':{k:winner[k] for k in SPEED_KEYS}}, sort_keys=False))
        atomic_text(session/'best_control.yaml', yaml.safe_dump({**yaml.safe_load((session/'control.yaml').read_text()),
                    **{k:winner[k] for k in PD_KEYS},
                    'leader_speed':winner['flight'], 'follower_speed_limit':winner['follower_limit']}, sort_keys=False))


def shell(script, env, *args, timeout=90):
    return subprocess.run(['bash', str(ROOT/'scripts'/script), *args], cwd=ROOT, env=env,
                          stdin=subprocess.DEVNULL, timeout=timeout).returncode


def landing_started(directory):
    # The mission log is unbuffered. Do not send a second interrupt while landing.
    try:
        with (directory/'mission.log').open('rb') as stream:
            stream.seek(max(0, stream.seek(0, os.SEEK_END)-65536))
            lines = stream.read().decode(errors='replace').splitlines()
        states = [line.rsplit(' -> ',1)[-1].strip() for line in lines
                  if line.startswith('MISSION STATE ') and ' -> ' in line]
        return bool(states and states[-1] in ('LANDING','COMPLETE','FAILED'))
    except OSError:
        return False


def interrupt_trial(directory, token):
    # PID is in the container namespace. Check the per-attempt token before signaling.
    try:
        pid = int((directory/'mission.pid').read_text())
    except (OSError, ValueError):
        return False
    script = ('import os,sys,signal; p=int(sys.argv[1]); token=sys.argv[2]; '
              'assert p>1; e=open(f"/proc/{p}/environ","rb").read().split(b"\\0"); '
              'assert ("SWARM_TUNING_TOKEN="+token).encode() in e; '
              'assert b"swarm_control.main" in open(f"/proc/{p}/cmdline","rb").read().split(b"\\0"); '
              'os.kill(p,signal.SIGINT)')
    try:
        return subprocess.run(['docker','exec','swarm-control','python3','-c',script,str(pid),token],
                              stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=5).returncode == 0
    except (OSError, subprocess.TimeoutExpired):
        return False


def candidate_args(p):
    args = ['--auto-land', '1']
    for key in PD_KEYS:
        args.extend(['--'+key.replace('_','-'), str(p[key])])
    return args


def write_candidate(template_path, output, p):
    template = yaml.safe_load(template_path.read_text())
    template['speeds'] = {key: p[key] for key in SPEED_KEYS}
    output.write_text(yaml.safe_dump(template, sort_keys=False))


def check_candidate(mission, control, world, p):
    from swarm_control.config import parse_configuration
    try:
        parse_configuration(['--world', str(world), '--formation', str(mission),
                             '--control', str(control), *candidate_args(p)])
    except SystemExit as exc:
        raise RuntimeError(f'Candidate configuration rejected: {mission}') from exc


def check_setup():
    base = parameters(yaml.safe_load(TEMPLATE.read_text()), yaml.safe_load(CONTROL.read_text()))
    if not valid(base):
        raise RuntimeError('Baseline speeds exceed configured controller limits')
    with tempfile.TemporaryDirectory() as temp:
        mission = Path(temp)/'mission.yaml'
        write_candidate(TEMPLATE, mission, base)
        check_candidate(mission, CONTROL, WORLD, base)
    print('Tuning baseline configuration OK (offline; Docker/Gazebo not tested).', flush=True)


def terminate_trial(process):
    """Stop only this attempt's host process group; never another mission."""
    for sig, timeout in ((signal.SIGTERM, 5), (signal.SIGKILL, 5)):
        try:
            os.killpg(process.pid, sig)
        except ProcessLookupError:
            pass
        try:
            process.wait(timeout=timeout)
            if sig == signal.SIGTERM:
                # The shell may have exited before its docker/tee children.
                try:
                    os.killpg(process.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
            return
        except subprocess.TimeoutExpired:
            if sig == signal.SIGKILL:
                raise


def run_trial(session, directory, p, env, token, timeout, stopping):
    write_candidate(session/'mission_template.yaml', directory/'mission.yaml', p)
    check_candidate(directory/'mission.yaml', CONTROL, WORLD, p)
    trial_env = dict(env, SWARM_TUNING_TRIAL=str(directory.relative_to(ROOT)), SWARM_TUNING_TOKEN=token)
    args = ['bash',str(ROOT/'scripts/mission.sh'),'tuning', *candidate_args(p)]
    started = time.monotonic()
    interrupted = sent = False
    stop_started = None
    with (directory/'console.log').open('w') as output:
        process = subprocess.Popen(args, cwd=ROOT, env=trial_env, stdin=subprocess.DEVNULL,
                                   stdout=output, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            while process.poll() is None:
                now = time.monotonic()
                if stopping() or now-started >= timeout:
                    if stop_started is None:
                        interrupted = stopping()
                        stop_started = now
                        (directory/'stop.request').touch()
                    if not sent and not landing_started(directory):
                        sent = interrupt_trial(directory, token)
                    if now-stop_started > 90:
                        # Only the benchmark subprocess group; stop.sh will clean the simulator.
                        terminate_trial(process)
                        break
                time.sleep(.5)
        finally:
            if process.poll() is None:
                terminate_trial(process)
    if stop_started is not None and interrupted:
        # A stop requested just as a flight completed need not waste that result.
        if process.returncode == 0:
            completed = evaluate(directory,0)
            if completed['status'] in ('accepted','rejected'):
                return completed
        return {'status':'interrupted','reason':'operator stop; retry same candidate'}
    if stop_started is not None:
        return {'status':'infrastructure','reason':'trial exceeded wall-clock timeout'}
    return evaluate(directory, process.returncode)


def run(session, timeout, max_trials=None):
    session.mkdir(parents=True, exist_ok=True)
    lock_path = ROOT/'logs/.tuning.lock'
    with lock_path.open('a') as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise RuntimeError('Another tuning session or lifecycle operation is running')
        run_locked(session, timeout, max_trials)


def run_locked(session, timeout, max_trials=None):
    stop = session/'stop.request'
    stop.unlink(missing_ok=True)
    requested = False
    def on_signal(*_):
        nonlocal requested
        requested = True
    signal.signal(signal.SIGINT, on_signal)
    signal.signal(signal.SIGTERM, on_signal)
    def stopping():
        return requested or stop.exists()
    state_file = session/'state.json'
    if state_file.exists():
        state = read_json(state_file)
        if state['fingerprint'] != fingerprint():
            raise RuntimeError('Workspace changed; use a new --session to keep experiments comparable')
        if state['status'] == 'complete':
            save(session,state)  # Rebuild exports if shutdown occurred after the checkpoint.
            print('Session already complete. Use status or a new --session.')
            return
        if state.get('active'):
            state['results'].append(dict(state['active'], status='interrupted', reason='unclean shutdown; retry'))
            state['active'] = None
    else:
        for source, target in [(TEMPLATE,'mission_template.yaml'),(CONTROL,'control.yaml'),(WORLD,'world.yaml'),
                               (ROOT/'simulation/as2/pid.yaml','as2_pid.yaml')]:
            shutil.copyfile(source, session/target)
        state = {'fingerprint':fingerprint(), 'stage_index':0, 'pending':[], 'results':[],
                 'active':None,'status':'paused','limits':LIMITS, 'initialized_stage':False}
    base = parameters(yaml.safe_load((session/'mission_template.yaml').read_text()),yaml.safe_load((session/'control.yaml').read_text()))
    if not valid(base):
        raise RuntimeError('Baseline speeds exceed configured controller limits')
    # Explicit resume after a rejected baseline retries it once; never bypass it.
    if state['stage_index'] == 0 and state['initialized_stage'] and not state['pending'] and not best_exploration(state):
        state['pending'] = [base]
    env = dict(os.environ, SWARM_TUNING_OWNER='1', SWARM_HEADLESS='1')
    state['status'] = 'running'
    save(session,state)
    owned = False
    try:
        # Dedicated headless container. Never force-stop an unrelated active mission.
        if shell('stop.sh',env) != 0:
            raise RuntimeError('Existing container is busy; finish its mission first')
        if stopping():
            return
        if shell('start.sh',env) != 0:
            raise RuntimeError('Could not start headless container')
        owned = True
        infra_failures = 0
        attempts = 0
        while not stopping() and state['stage_index'] < len(STAGES):
            if shutil.disk_usage(session).free < 2 * 1024**3:
                raise RuntimeError('Less than 2 GiB free; session saved. Free disk space before resuming.')
            stage = STAGES[state['stage_index']]
            if not state['initialized_stage']:
                state['pending'] = next_stage(state,base)
                state['initialized_stage'] = True
                save(session,state)
            if not state['pending']:
                if stage == 'baseline' and not best_exploration(state):
                    raise RuntimeError('Baseline failed safety/quality criteria. Inspect results before tuning.')
                state['stage_index'] += 1
                state['initialized_stage'] = False
                save(session,state)
                continue
            if max_trials is not None and attempts >= max_trials:
                break
            p = state['pending'][0]
            index = len(state['results'])+1
            token = uuid.uuid4().hex
            trial = session/'trials'/f'{index:04d}-{stage}-{token[:8]}'
            trial.mkdir(parents=True)
            entry = {'attempt':index,'stage':stage,'directory':str(trial.relative_to(session)), 'params':p}
            state['active'] = entry
            save(session,state)
            print(f'[{index}] {stage}: {p}', flush=True)
            result = run_trial(session,trial,p,env,token,timeout,stopping)
            attempts += 1
            state['results'].append({**entry,**result})
            state['active'] = None
            if result['status'] in ('accepted','rejected'):
                state['pending'].pop(0)
                infra_failures = 0
            else:
                infra_failures += 1
            save(session,state)
            print(f'[{index}] {result}', flush=True)
            if result['status'] == 'interrupted':
                break
            if result['status'] == 'infrastructure':
                if infra_failures >= MAX_INFRA_FAILURES:
                    raise RuntimeError(f'{MAX_INFRA_FAILURES} consecutive infrastructure failures. Session saved; inspect {trial / "console.log"}.')
                if max_trials is not None and attempts >= max_trials:
                    break
                if shell('stop.sh',env) != 0:
                    raise RuntimeError('Could not reset container')
                owned = False
                if stopping():
                    break
                if shell('start.sh',env) != 0:
                    raise RuntimeError('Could not restart container')
                owned = True
        if state['stage_index'] == len(STAGES):
            state['status'] = 'complete'
            if not confirmed(state):
                print('No candidate passed all three confirmation runs. No best settings exported.', flush=True)
    finally:
        if state['status'] != 'complete':
            state['status'] = 'paused'
        try:
            save(session,state)
        finally:
            if owned and shell('stop.sh',env) != 0:
                print('Container stop not confirmed; inspect scripts/status.sh.', flush=True)
        print(f'Session {state["status"]}: {session}', flush=True)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action', nargs='?', choices=('run','resume','stop','status','check'), default='run')
    parser.add_argument('--session', default='main', help='Named independent tuning session')
    parser.add_argument('--timeout', type=float, default=DEFAULT_TIMEOUT, help='Per-attempt wall-clock timeout in seconds')
    parser.add_argument('--max-trials', type=int, help='Pause after this many attempts (including retries)')
    args = parser.parse_args(argv)
    if not re.fullmatch(r'[A-Za-z0-9_-]+',args.session) or not math.isfinite(args.timeout) or args.timeout < 60:
        parser.error('Invalid session name or timeout (<60 s)')
    if args.max_trials is not None and args.max_trials < 1:
        parser.error('--max-trials must be positive')
    session = LOG_ROOT/args.session
    if args.action == 'check':
        try:
            check_setup()
        except (RuntimeError, OSError, ValueError, KeyError, yaml.YAMLError) as exc:
            print(f'Tuning check failed: {exc}', flush=True)
            return 1
    elif args.action == 'stop':
        if not (session/'state.json').exists():
            parser.error('Session does not exist')
        (session/'stop.request').touch()
        print('Stop requested. Active trial will be interrupted and retried on resume.')
    elif args.action == 'status':
        if not (session/'state.json').exists():
            parser.error('Session does not exist')
        state = read_json(session/'state.json')
        stage = STAGES[state['stage_index']] if state['stage_index'] < len(STAGES) else 'finished'
        print(json.dumps({'status':state['status'],'stage':stage,'active':state['active']},indent=2))
        print(f'Attempts: {len(state["results"])}; remaining in current batch: {len(state["pending"])}')
        print(f'Best provisional: {best_exploration(state)}')
        print(f'Confirmed candidates: {len(confirmed(state))}')
    else:
        if args.action == 'resume' and not (session/'state.json').exists():
            parser.error('Session does not exist; use run first')
        try:
            run(session,args.timeout,args.max_trials)
        except (RuntimeError,OSError,subprocess.TimeoutExpired,ValueError) as exc:
            print(f'Tuning paused: {exc}', flush=True)
            return 1
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
