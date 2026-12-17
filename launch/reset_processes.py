"""Stop only the previous simulation's tmux processes, then verify shutdown."""
import os
import signal
import subprocess
import time
from dataclasses import dataclass
from pathlib import Path


@dataclass(frozen=True)
class Process:
    pid: int
    parent: int
    session: int
    started: int
    state: str

    @property
    def identity(self):
        return self.pid, self.started

    @property
    def alive(self):
        return self.state not in ('Z', 'X', 'x')


def read_process(pid):
    try:
        fields = Path(f'/proc/{pid}/stat').read_text().rsplit(')', 1)[1].split()
        return Process(pid, int(fields[1]), int(fields[3]), int(fields[19]), fields[0])
    except (OSError, ValueError, IndexError):
        return None


def snapshot():
    result = {}
    for path in Path('/proc').iterdir():
        if path.name.isdecimal():
            p = read_process(int(path.name))
            if p is not None:
                result[p.pid] = p
    return result


def tmux(*args):
    return subprocess.run(['tmux', *args], capture_output=True, text=True, timeout=5)


def sessions_exist():
    result = tmux('list-sessions')
    if result.returncode == 0:
        return bool(result.stdout.strip())
    if any(s in result.stderr.lower() for s in ('no server running', 'no sessions', 'failed to connect to server', 'no such file or directory')):
        return False
    raise RuntimeError(f'Cannot verify tmux sessions: {result.stderr.strip()}')


class Tracker:
    def __init__(self, roots, processes):
        if not roots or any(pid not in processes for pid in roots):
            raise RuntimeError('A simulation pane disappeared before its processes could be identified')
        self.known = {processes[pid].identity for pid in roots}
        self.sessions = {processes[pid].session for pid in roots}
        if 1 in self.sessions or os.getsid(0) in self.sessions or os.getpid() in roots:
            raise RuntimeError('Simulation processes are not isolated in their own sessions')
        self.known.update(p.identity for p in processes.values() if p.pid in self.sessions and p.session == p.pid)
        self.refresh(processes)

    def refresh(self, processes):
        # Catch descendants and same-session processes even after reparenting.
        # A session ID can be reused only after that session has disappeared.
        # Do not adopt a newly created session leader with a reused identity.
        for sid in tuple(self.sessions):
            leader = processes.get(sid)
            if leader and leader.session == sid and leader.identity not in self.known:
                self.sessions.remove(sid)
        owned = {p.pid for p in processes.values()
                 if p.identity in self.known or p.session in self.sessions}
        while True:
            children = {p.pid for p in processes.values() if p.parent in owned}
            if children <= owned:
                break
            owned |= children
        self.known.update(processes[pid].identity for pid in owned)
        return [processes[pid] for pid in sorted(owned) if processes[pid].alive]


def signal_process(p, sig):
    # pidfd protects against PID reuse between the identity check and the signal.
    fd = None
    try:
        if hasattr(os, 'pidfd_open') and hasattr(signal, 'pidfd_send_signal'):
            try:
                fd = os.pidfd_open(p.pid)
            except OSError as exc:
                if exc.errno not in (22, 38, 95):
                    raise
        current = read_process(p.pid)
        if current is None or current.identity != p.identity or not current.alive:
            return
        if fd is not None:
            signal.pidfd_send_signal(fd, sig)
        else:
            os.kill(p.pid, sig)
    except ProcessLookupError:
        pass
    finally:
        if fd is not None:
            os.close(fd)


def wait_for_exit(tracker, seconds):
    deadline = time.monotonic() + seconds
    while True:
        live = tracker.refresh(snapshot())
        if not live or time.monotonic() >= deadline:
            return live
        time.sleep(0.25)


def describe(processes):
    for p in processes:
        try:
            command = Path(f'/proc/{p.pid}/cmdline').read_bytes().replace(b'\0', b' ').decode(errors='replace')
        except OSError:
            command = '<exited>'
        print(f'  PID {p.pid} [{p.state}]: {command[:240]}', flush=True)


def shutdown(tracker, panes):
    print('Reset: stopping previous simulation (Ctrl+C).', flush=True)
    for pane in panes:
        tmux('send-keys', '-t', pane, 'C-c')
    live = wait_for_exit(tracker, 10)
    for sig, grace in ((signal.SIGTERM, 5), (signal.SIGKILL, 5)):
        if not live:
            break
        print(f'Reset: {len(live)} simulation processes remain; sending {sig.name}.', flush=True)
        describe(live)
        for p in live:
            signal_process(p, sig)
        live = wait_for_exit(tracker, grace)
    if live:
        describe(live)
        raise RuntimeError('Simulation processes did not exit')
    # A lingering tmux server/session (e.g. remain-on-exit) must not block reset.
    # All its originally tracked live pane processes have now exited.
    if sessions_exist():
        tmux('kill-server')
    if tracker.refresh(snapshot()) or sessions_exist():
        raise RuntimeError('Simulation shutdown not confirmed')


def main():
    state = Path('/tmp')
    marker = state / 'swarm_restart_incomplete'
    ready = state / 'swarm_ready'
    active = state / 'swarm_sim_active'
    try:
        result = tmux('list-panes', '-a', '-F', '#{pane_id} #{pane_pid}')
        panes = [line.split() for line in result.stdout.splitlines() if line.strip()]
        if not panes:
            if active.exists() or ready.exists() or sessions_exist():
                raise RuntimeError('Previous simulation shutdown cannot be verified (no panes)')
            print('Container idle; nothing to reset.')
            return 0
        marker.touch()
        ready.unlink(missing_ok=True)
        tracker = Tracker([int(pid) for _, pid in panes], snapshot())
        shutdown(tracker, [pane for pane, _ in panes])
        for name in ('swarm_mission_started', 'swarm_sim_active', 'swarm_scenario', 'swarm_log_dir', 'swarm_restart_incomplete'):
            (state / name).unlink(missing_ok=True)
        print('Previous simulation stopped; container remains running.')
        return 0
    except (RuntimeError, OSError, subprocess.SubprocessError, ValueError) as exc:
        marker.touch()
        print(f'Reset failed: {exc}. No new simulation started. Use stop.sh and start.sh.', flush=True)
        return 1


if __name__ == '__main__':
    raise SystemExit(main())
