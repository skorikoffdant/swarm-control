"""World-aligned formation flight, native GoTo and stopped heading changes."""
import math
from .geometry import angle_delta
from .safety import check_wall_segments
from .timing import run_maneuver

HEIGHT = 1.5
STILL_SPEED = .12
ARRIVAL_TOLERANCE = .25
YAW_ARRIVAL_TOLERANCE = math.radians(10.)
TURN_TIMEOUT = 25.
WAYPOINT_TIMEOUT = 55.

def pre_turn(group, course):
    group.safety.check()
    group.enable_speed(group.leaders.values())
    anchors = {n: tuple(a.position) for n, a in group.leaders.items()}
    print(f'Pre-turn: {math.degrees(course):.1f} deg')
    def tick(now, log):
        group.hold_leaders(anchors, course)
        errors = group.track(course)
        yaw_error = max(abs(angle_delta(course, a.yaw)) for a in group.agents.values())
        max_error = max(errors.values(), default=0.)
        speed = group.max_speed()
        held = all(math.dist(a.position, anchors[n]) < .18 for n, a in group.leaders.items())
        stable = yaw_error < math.radians(7.) and max_error < .22 and speed < STILL_SPEED and held
        if log:
            print(f'  turn: yaw={math.degrees(yaw_error):.1f} deg, error={max_error:.2f} m, speed={speed:.2f} m/s')
        return stable

    run_maneuver(group, tick, TURN_TIMEOUT, .8, 'Group did not turn and settle')
    for a in group.leaders.values():
        a.publish((0., 0., 0.), 0., False)
    print('Turn complete. All settled.')


def fly_world(group, targets):
    if group.config.walls:
        refs = dict(targets)
        refs.update({n: tuple(a + b for a, b in zip(targets[group.formation.followers[n]], group.formation.offsets[n]))
                     for n, agent in group.followers.items()})
        check_wall_segments(((group.agents[n].position, p) for n, p in refs.items()), group.config.walls, group.config.wall_reference)
    print('Waypoint:', targets)
    for n, a in group.leaders.items():
        a.go_to(targets[n], group.args.leader_speed)
    samples = []
    longest_leg = max(math.dist(agent.position, targets[name])
                      for name, agent in group.leaders.items())
    timeout = max(WAYPOINT_TIMEOUT, 2. * longest_leg / group.args.leader_speed + 15.)
    def tick(now, log):
        errors = group.track()
        max_error = max(errors.values(), default=0.)
        samples.append(max_error)
        close = all(a.goal_reached() and math.dist(a.position, targets[n]) < ARRIVAL_TOLERANCE
                    for n, a in group.leaders.items())
        yaw_error = group.follower_yaw_error()
        stable = (close and max_error < ARRIVAL_TOLERANCE and
                  yaw_error < YAW_ARRIVAL_TOLERANCE and group.max_speed() < STILL_SPEED)
        if log:
            print('  leaders:', {n: tuple(round(x, 2) for x in a.position) for n, a in group.leaders.items()},
                  'formation error:', {n: round(e, 2) for n, e in errors.items()})
        return stable

    run_maneuver(group, tick, timeout, .5, 'Waypoint did not converge', strict=True)
    print(f'  Converged | mean max error={sum(samples)/len(samples):.3f} m | peak={max(samples):.3f} m')
