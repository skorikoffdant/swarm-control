"""Group maneuvers. ROS communication belongs to Fleet, not this module."""
import math
import select
import sys
import time

from .controllers import FOLLOW_HZ
from .geometry import angle_delta
from .formation import TRANSITION_ERROR, AdaptiveClock, plan_batches, batch_duration, sample_batch
from .safety import check_wall_segments, StaleTelemetry
from .world import pre_turn, HEIGHT, STILL_SPEED, TURN_TIMEOUT
from .timing import run_maneuver, Every


def connect_and_arm(fleet):
    agents = list(fleet.agents.values())
    for agent in agents:
        agent.request('connect')
    fleet.wait_commands(agents)
    for agent in agents:
        print(f'{agent.name}: arm / offboard', flush=True)
        # Record the attempt before sending arm; an interrupted acknowledgement
        # does not prove that the platform stayed disarmed.
        fleet.prepared.append(agent)
        agent.request('arm')
        fleet.wait_commands([agent])
        agent.request('offboard')
        fleet.wait_commands([agent])


def takeoff(fleet):
    print('Taking off ...')
    for agent in fleet.prepared:
        agent.request('takeoff', HEIGHT, .5)
    deadline = time.monotonic() + 75.
    while time.monotonic() < deadline:
        fleet.spin(.05)
        fleet.check_workers()
        if all(a.goal_reached() and a.position is not None and
               math.dist(a.position, (*fleet.config.origins[n][:2], HEIGHT)) < .50
               for n, a in fleet.agents.items()):
            try:
                fleet.safety.check()
            except StaleTelemetry:
                continue
            break
    else:
        raise TimeoutError('Takeoff timed out')
    fleet.check_workers()
    fleet.enable_speed(fleet.followers.values())
    calibrate_yaw(fleet)
    align_followers(fleet)


def hold(fleet, path=None, path_leader=None):
    auto_land = fleet.args.auto_land
    if auto_land is None:
        print('Route complete. Holding formation at 30 Hz. Press Enter to land ...', flush=True)
    else:
        print(f'Route complete. Automatic landing after {auto_land:g} s.', flush=True)
    log = Every(3.)
    started = None
    for now in fleet.ticks():
        if started is None:
            started = now
        errors = (fleet.track() if path is None else
                  fleet.track_path(path.references(path_leader, path.length, 0.)))
        if log(now):
            print(f'  holding: error={max(errors.values(), default=0.):.2f} m, speed={fleet.max_speed():.2f} m/s', flush=True)
        if auto_land is not None:
            if now - started >= auto_land:
                return
        elif select.select([sys.stdin], [], [], 0)[0]:
            sys.stdin.readline()
            return


def land(fleet):
    if not fleet.running():
        return False
    if not fleet.prepared:
        return True
    # Landing is a best-effort cleanup, including after safety/watchdog faults.
    # Do not stop workers before they have sent the native landing action.
    remaining = {a.name: a for a in fleet.prepared}
    requested = {}
    failed = set()
    deadline = time.monotonic() + 40.
    while fleet.running() and time.monotonic() < deadline:
        fleet.spin(.03)
        for name, agent in list(remaining.items()):
            process = fleet.workers.get(name)
            if process is None or process.poll() is not None:
                print(f'{name}: worker unavailable for landing', flush=True)
                failed.add(name)
                del remaining[name]
            elif not agent.pending:
                try:
                    agent.request('land', .4)
                    requested[name] = agent
                except Exception as exc:
                    print(f'{name}: land warning: {exc}', flush=True)
                    failed.add(name)
                del remaining[name]
        for agent in fleet.agents.values():
            if agent.speed_mode and agent.quat is not None:
                try:
                    agent.publish((0., 0., 0.), 0., False)
                except Exception as exc:
                    print(f'{agent.name}: stop warning: {exc}', flush=True)
        for name, agent in list(requested.items()):
            if not agent.pending and agent.status.get('command_error'):
                print(f'{name}: landing failed: {agent.status["command_error"]}', flush=True)
                failed.add(name)
                del requested[name]
        if not remaining and all(a.goal_reached() for a in requested.values()):
            break
        time.sleep(.02)
    # A successful native result confirms the AS2 action, not a contact sensor.
    complete = (not remaining and not failed and len(requested) == len(fleet.prepared) and
                all(a.goal_reached() for a in requested.values()))
    if not complete:
        print('Landing not confirmed for every prepared drone', flush=True)
    return complete


def switch_roles(fleet, event):
    print(f'ROLE CHANGE after waypoint {event.after_waypoint}', flush=True)
    # Enter a common hover state using the same tested turn/settle routine.
    # Preserve the current heading; no spatial reconfiguration is requested.
    course = fleet.leaders[next(iter(fleet.leaders))].yaw
    pre_turn(fleet, course)
    fleet.safety.check()
    if fleet.max_speed() >= STILL_SPEED:
        raise RuntimeError('Role change requires settled formation')
    positions = {name: tuple(agent.position) for name, agent in fleet.agents.items()}
    if not all(agent.speed_mode for agent in fleet.agents.values()):
        raise RuntimeError('Role change requires SPEED mode on all drones')
    fleet.formation.change_roles(event, positions)
    print('New leaders:', ', '.join(fleet.formation.leaders), flush=True)
    print('New followers:', fleet.formation.followers, flush=True)
    # Keep new leaders actively anchored while their new followers settle.
    anchors = {n: positions[n] for n in fleet.leaders}

    def tick(now, log):
        fleet.hold_leaders(anchors, course)
        errors = fleet.track(course)
        stable = (max(errors.values(), default=0.) < .22 and
                  fleet.max_speed() < STILL_SPEED and
                  all(math.dist(a.position, anchors[n]) < .18 for n, a in fleet.leaders.items()) and
                  all(abs(angle_delta(course, a.yaw)) < math.radians(7.) for a in fleet.agents.values()))
        return stable

    run_maneuver(fleet, tick, TURN_TIMEOUT, .8, 'New roles did not settle')
    print('ROLE CHANGE complete. New group settled.', flush=True)
    return positions


def change_formation(fleet, event):
    if len(fleet.leaders) != 1:
        raise RuntimeError('Formation change requires one leader')
    leader, agent = next(iter(fleet.leaders.items()))
    course = agent.yaw
    print(f'FORMATION CHANGE after waypoint {event.after_waypoint}', flush=True)
    # Same verified hover/settle routine as role switching. Do not rotate
    # geometry with yaw: all offsets stay in world axes.
    pre_turn(fleet, course)
    fleet.safety.check()
    if fleet.max_speed() >= STILL_SPEED:
        raise RuntimeError('Formation change requires stopped group')
    anchors = {leader: tuple(agent.position)}
    offsets = dict(fleet.formation.offsets)
    reshape_started = time.monotonic()
    _parallel_reshape(fleet, event, leader, agent, anchors, course, offsets)
    print(f"FORMATION CHANGE complete. New offsets: {fleet.formation.offsets} | "
          f"elapsed={time.monotonic()-reshape_started:.1f} s", flush=True)


def _parallel_reshape(fleet, event, leader, agent, anchors, course, offsets):
    batches = plan_batches(leader, offsets, event)
    check_reshape_walls(fleet, (s for batch in batches for s in batch.segments), anchors[leader])
    speed = min(event.speed, .5 * fleet.args.follower_speed_limit)
    nominal = sum(batch_duration(b, speed) for b in batches)
    print(f'  Planned {len(batches)} parallel batches; nominal={nominal:.1f} s; '
          f'peak reference speed={speed:.2f} m/s', flush=True)
    for index, batch in enumerate(batches, 1):
        duration = batch_duration(batch, speed)
        clock = AdaptiveClock(duration)
        previous = None
        targets = {s.name: s.start for s in batch.segments}
        print(f'  batch {index}/{len(batches)}: {list(targets)} '
              f'({duration:.1f} s nominal, clearance={batch.clearance:.2f} m)', flush=True)

        def tick(now, log):
            nonlocal previous, targets
            # Measure lag against the LAST commanded reference, not the next one.
            lag = max((math.dist(a.position, tuple(x + y for x, y in zip(
                agent.position, targets.get(n, fleet.formation.offsets[n]))))
                for n, a in fleet.followers.items()), default=0.)
            if lag > TRANSITION_ERROR:
                raise RuntimeError(f'Formation tracking error {lag:.3f} m too high')
            elapsed, scale = clock.advance(0. if previous is None else now - previous, lag)
            previous = now
            targets, rates = sample_batch(batch, elapsed, duration, scale)
            fleet.hold_leaders(anchors, course)
            errors = fleet.track(course, offsets=targets, offset_rates=rates,
                             max_error=TRANSITION_ERROR)
            max_error = max(errors.values(), default=0.)
            held = math.dist(agent.position, anchors[leader]) < .18
            yaw_error = max(abs(angle_delta(course, a.yaw)) for a in fleet.agents.values())
            stable = (elapsed >= duration and held and max_error < .18 and
                      fleet.max_speed() < STILL_SPEED and yaw_error < math.radians(7.))
            if log:
                print(f'    reshape: {100.*elapsed/duration:.0f}% '
                      f'error={max_error:.2f} m speed={fleet.max_speed():.2f} m/s '
                      f'phase_rate={scale:.2f}', flush=True)
            return stable

        run_maneuver(fleet, tick, 4. * duration + TURN_TIMEOUT + 1., .8,
                     f'Formation batch {index} did not settle')
        for seg in batch.segments:
            fleet.formation.offsets[seg.name] = seg.end


def check_reshape_walls(fleet, segments, anchor):
    world_segments = ((tuple(x + y for x, y in zip(anchor, segment.start)),
                       tuple(x + y for x, y in zip(anchor, segment.end)))
                      for segment in segments)
    check_wall_segments(world_segments, fleet.config.walls,
                        fleet.config.wall_reference)


def calibrate_yaw(fleet):
    # Preserve the original follower-only calibration when followers exist.
    # The shared sign is an assumption inherited from homogeneous Gazebo models.
    sample = fleet.followers or fleet.leaders
    if not fleet.followers:
        fleet.enable_speed(sample.values())
    fleet.safety.check()
    start = {n: a.yaw for n, a in sample.items()}
    print('Checking yaw sign in hover (+0.16 rad/s pulse) ...')
    for _ in fleet.ticks(2.2):
        for a in sample.values():
            a.publish((0., 0., 0.), .16)
    for _ in fleet.ticks(10. / FOLLOW_HZ):
        for a in sample.values():
            a.publish((0., 0., 0.), 0., False)
    observed = {n: angle_delta(a.yaw, start[n]) for n, a in sample.items()}
    print('Observed yaw delta (deg):', {n: round(math.degrees(v), 1) for n, v in observed.items()})
    if any(abs(v) < math.radians(3.) for v in observed.values()):
        raise RuntimeError('Insufficient yaw response')
    signs = {1 if v > 0 else -1 for v in observed.values()}
    if len(signs) != 1:
        raise RuntimeError('Inconsistent yaw direction')
    sign = signs.pop()
    for a in fleet.agents.values():
        a.yaw_sign = sign
    print(f'Yaw sign: {sign:+d}')


def align_followers(fleet):
    if not fleet.followers:
        return
    def tick(now, log):
        errors = fleet.track()
        stable = fleet.follower_yaw_error() < math.radians(7.) and max(errors.values(), default=0.) < .22
        return stable

    run_maneuver(fleet, tick, 14., .6, 'Could not re-align follower yaw within 14 s')
    print('Followers aligned.')

