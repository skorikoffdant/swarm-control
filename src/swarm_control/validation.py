"""Validate the named mission format before ROS starts, then preflight its route."""
import math
from itertools import combinations

from .formation import (RoleChange, FormationChange, REFERENCE_CLEARANCE,
                        plan_batches)
from .plan import compile_route
from .course import leg_course, event_in_world
from .geometry import rotate_xy, finite
from .path import ColumnPath
from .safety import MIN_SEPARATION, WALL_REFERENCE, check_wall_segments, check_rotation_walls

def mapping(value, label, keys=None):
    if not isinstance(value, dict) or (keys is not None and set(value) - set(keys)):
        raise ValueError(f'{label}: expected mapping with supported keys {keys or ""}')
    return value


def speeds_config(raw):
    values = mapping(raw, 'speeds', ('flight', 'reshape', 'path_straight', 'path_turn', 'follower_limit'))
    limits = {'flight': (.05, .8), 'reshape': (.05, .7), 'path_straight': (.05, .7),
              'path_turn': (.05, .7), 'follower_limit': (.05, 3.)}
    for key, value in values.items():
        lo, hi = limits[key]
        finite(value, f'speeds.{key}', lo, hi)
    if values.get('path_turn', 0.) > values.get('path_straight', math.inf):
        raise ValueError('speeds.path_turn must not exceed path_straight')
    return dict(values)


def vector(value, n):
    if not isinstance(value, (list, tuple)) or len(value) != n:
        raise ValueError(f'Expected {n} coordinates, got {value!r}')
    return tuple(finite(x, 'Coordinate') for x in value)


def validate_roles(positions, names, assignments):
    if not isinstance(names, (list, tuple)) or not names or any(not isinstance(n, str) for n in names) or len(set(names)) != len(names):
        raise ValueError('leaders must be a non-empty list of unique drone names')
    if not set(names) <= positions.keys():
        raise ValueError('Unknown leader in configuration')
    if not isinstance(assignments, dict) or set(assignments) & set(names):
        raise ValueError('followers must be a mapping and cannot include leaders')
    if not set(assignments) <= positions.keys():
        raise ValueError('Unknown follower in configuration')
    remaining = set(positions) - set(names) - assignments.keys()
    if remaining and len(names) != 1:
        raise ValueError(f'Assign each follower explicitly: {sorted(remaining)}')
    followers = {n: assignments.get(n, names[0]) for n in positions if n not in names}
    for name, leader in followers.items():
        if not isinstance(leader, str) or leader not in names:
            raise ValueError(f'{name}: parent {leader!r} is not a leader')
    return tuple(names), followers


def validate_clearance(raw):
    clearance = mapping(raw, 'clearance', ('live', 'spawn', 'reference', 'wall_reference'))
    live = float(clearance.get('live', MIN_SEPARATION))
    spawn = float(clearance.get('spawn', 1.6))
    reference = float(clearance.get('reference', REFERENCE_CLEARANCE))
    if not (all(math.isfinite(x) for x in (live, spawn, reference)) and
            live >= .8 and spawn >= live + .15 - 1e-9 and reference >= live + .15 - 1e-9):
        raise ValueError('clearance: live >= 0.8 m; spawn/reference >= live + 0.15 m')
    wall_reference = float(clearance.get('wall_reference', WALL_REFERENCE))
    if not math.isfinite(wall_reference) or not .70 <= wall_reference <= 2.:
        raise ValueError('clearance.wall_reference must be 0.70..2 m (live wall threshold remains 0.45 m)')
    return live, spawn, reference, wall_reference


def validate_world(world, spawn):
    origins = {}
    if not isinstance(world.get('drones'), list) or not world['drones']:
        raise ValueError('World must contain at least one drone')
    for drone in world['drones']:
        name = drone['model_name']
        if not isinstance(name, str) or not name or name in origins:
            raise ValueError(f'Invalid or duplicate drone name: {name!r}')
        origins[name] = vector(drone['xyz'], 3)
    for a, b in combinations(origins, 2):
        if math.dist(origins[a][:2], origins[b][:2]) < spawn - 1e-9:
            raise ValueError(f'{a} and {b}: horizontal spawn spacing below {spawn:g} m')
    return origins


def validate_waypoints(raw):
    wps = mapping(raw, 'waypoints')
    if not wps or any(not isinstance(n, str) or not n for n in wps):
        raise ValueError('waypoints must use nonempty names')
    waypoints = {name: vector(point, 2) for name, point in wps.items()}
    previous = (0., 0.)
    for point in waypoints.values():
        if math.dist(point, previous) < 1e-6:
            raise ValueError('Consecutive waypoints must differ')
        previous = point
    return waypoints


def validate_formations(raw):
    formations = {}
    for name, definition in mapping(raw, 'formations').items():
        if not isinstance(name, str) or not name.strip():
            raise ValueError('Formation names must be nonempty strings')
        label = f'formations.{name}'
        offsets = mapping(mapping(definition, label, ('offsets',)).get('offsets'), f'{label}.offsets')
        if not offsets:
            raise ValueError(f'{label}.offsets must not be empty')
        geometry = {}
        for drone, point in offsets.items():
            if not isinstance(drone, str) or not drone.strip():
                raise ValueError(f'{label}.offsets: expected drone names')
            xyz = vector(point, 3)
            if abs(xyz[2]) > 1e-8:
                raise ValueError(f'{label}.offsets: horizontal geometry only (Z = 0)')
            geometry[drone] = xyz
        formations[name] = geometry
    return formations


def waypoint_index(name, indices):
    if not isinstance(name, str) or name not in indices:
        raise ValueError(f'Unknown waypoint {name!r}')
    return indices[name]


def validate_paths(raw, indices):
    path = mapping(raw, 'path', ('corner_radius', 'sections'))
    radius = float(path.get('corner_radius', 1.2))
    if not math.isfinite(radius) or not .1 <= radius <= 20.:
        raise ValueError('path.corner_radius must be 0.1..20 m')
    bounds = {}
    for name, points in mapping(path.get('sections', {}), 'path.sections').items():
        if not isinstance(name, str) or not name or not isinstance(points, list) or len(points) < 2:
            raise ValueError('PATH section must list entry and at least one following waypoint')
        steps = [waypoint_index(n, indices) for n in points]
        if steps != list(range(steps[0], steps[-1] + 1)):
            raise ValueError(f'PATH section {name}: waypoints must be contiguous in mission order')
        bounds[name] = steps[0], steps[-1]
    return radius, bounds


def validate_role_events(raw, origins, indices):
    changes = []
    for name, event in mapping(raw, 'change_roles_after_wp').items():
        step = waypoint_index(name, indices)
        if step >= len(indices):
            raise ValueError('role changes must be before the final waypoint')
        event = mapping(event, f'role change {name}', ('leaders', 'followers'))
        leaders, followers = validate_roles(origins, event.get('leaders'), event.get('followers', {}))
        changes.append(RoleChange(step, leaders, followers))
    return tuple(sorted(changes, key=lambda event: event.after_waypoint))


def validate_formation_events(raw, formations, indices, bounds, speeds, reference):
    changes = []
    used_sections = set()
    for name, event in mapping(raw, 'change_formation_after_wp').items():
        step = waypoint_index(name, indices)
        if step >= len(indices):
            raise ValueError('formation changes must be before the final waypoint')
        event = mapping(event, f'formation change {name}',
                        ('formation', 'mode', 'path', 'until_wp', 'speed', 'order', 'via'))
        shape = event.get('formation')
        if not isinstance(shape, str) or shape not in formations:
            raise ValueError(f'{name}: unknown formation {shape!r}')
        offsets = dict(formations[shape])
        order = event.get('order', list(offsets))
        if not isinstance(order, list) or any(not isinstance(n, str) for n in order) or len(order) != len(offsets) or set(order) != set(offsets):
            raise ValueError('order must list each follower exactly once')
        raw_via = mapping(event.get('via', {}), 'via')
        if not set(raw_via) <= set(offsets) or any(not isinstance(points, list) for points in raw_via.values()):
            raise ValueError('via must map follower names to intermediate offset lists')
        via = {n: tuple(vector(v, 3) for v in points) for n, points in raw_via.items()}
        if any(abs(v[2]) > 1e-8 for points in via.values() for v in points):
            raise ValueError('Horizontal geometry changes only (offset z = 0)')
        speed = float(event.get('speed', speeds.get('reshape', .25)))
        if not .05 <= speed <= .70:
            raise ValueError('formation change speed must be 0.05..0.70 m/s')
        frame = event.get('mode', 'world')
        if frame not in ('world', 'course', 'path'):
            raise ValueError('formation change mode must be world, course or path')
        until = None
        if frame == 'path':
            section = event.get('path')
            if (not isinstance(section, str) or section not in bounds or section in used_sections
                    or bounds[section][0] != step or 'until_wp' in event):
                raise ValueError(f'{name}: PATH must reference one unused section starting at this waypoint')
            used_sections.add(section)
            until = bounds[section][1]
            if any(v[0] >= 0 or abs(v[1]) > 1e-8 or abs(v[2]) > 1e-8 for v in offsets.values()):
                raise ValueError('PATH requires a column with negative X offsets and zero Y/Z')
        elif 'path' in event:
            raise ValueError('path section can only be used with mode: path')
        elif 'until_wp' in event:
            until = waypoint_index(event['until_wp'], indices)
            if frame != 'course' or until <= step:
                raise ValueError('until_wp requires course and a later valid waypoint')
        changes.append(FormationChange(step, offsets, tuple(order), via, speed, reference, frame, until))
    if used_sections != set(bounds):
        raise ValueError('Every PATH section must be activated by change_formation_after_wp')
    return tuple(sorted(changes, key=lambda event: event.after_waypoint))


def validate_environment(raw):
    environment = mapping(raw, 'environment', ('walls',))
    walls = mapping(environment.get('walls', {}), 'environment.walls')
    if any(not isinstance(name, str) or not name for name in walls):
        raise ValueError('Wall names must be nonempty strings')
    walls = tuple(vector(wall, 4) for wall in walls.values())
    if any(w[0] >= w[2] or w[1] >= w[3] for w in walls):
        raise ValueError('Invalid wall bounds')
    return walls


def validate_event_order(role_changes, formation_changes, total):
    for event in formation_changes:
        if event.frame in ('course', 'path'):
            end = event.end_waypoint(total)
            if any(event.after_waypoint < e.after_waypoint < end for e in (*role_changes, *formation_changes)):
                raise ValueError('No events inside an active course/path frame')


def validate_mission(world, raw):
    mapping(raw, 'mission', ('speeds', 'initial_roles', 'formations', 'clearance', 'waypoints',
                            'path', 'change_roles_after_wp', 'change_formation_after_wp', 'environment'))
    speeds = speeds_config(raw.get('speeds', {}))
    live, spawn, reference, wall_reference = validate_clearance(raw.get('clearance', {}))
    origins = validate_world(world, spawn)
    initial = mapping(raw.get('initial_roles'), 'initial_roles', ('leaders', 'followers'))
    leaders, followers = validate_roles(origins, initial.get('leaders'), initial.get('followers', {}))
    formations = validate_formations(raw.get('formations', {}))
    route = validate_waypoints(raw.get('waypoints'))
    indices = {name: i for i, name in enumerate(route, 1)}
    radius, bounds = validate_paths(raw.get('path', {}), indices)
    roles = validate_role_events(raw.get('change_roles_after_wp', {}), origins, indices)
    geometry = validate_formation_events(raw.get('change_formation_after_wp', {}), formations,
                                         indices, bounds, speeds, reference)
    walls = validate_environment(raw.get('environment', {}))
    validate_event_order(roles, geometry, len(route))
    steps = compile_route(tuple(route.values()), roles, geometry)
    preflight(origins, leaders, followers, tuple(route.values()), steps, radius,
              reference, walls, wall_reference)
    return dict(origins=origins, leaders=leaders, followers=followers, route=route,
                role_changes=roles, formation_changes=geometry, min_separation=live,
                min_spawn_spacing=spawn, reference_clearance=reference, path_corner_radius=radius,
                walls=walls, wall_reference=wall_reference, speeds=speeds, steps=steps)


def preflight(origins, leaders, followers, waypoints, steps, radius,
              reference, walls, wall_reference):
    """Check nominal geometry using exactly the steps executed during flight."""
    positions = {n: (*p[:2], 0.) for n, p in origins.items()}
    for action, step, event in steps:
        if action == 'leg':
            if event is not None:
                leader = next(iter(leaders))
                heading = leg_course(waypoints, step - 1)
                previous = leg_course(waypoints, max(event.after_waypoint, step - 2))
                check_rotation_walls(positions[leader], event.offsets, previous, heading,
                                     walls, wall_reference)
                positions.update({n: tuple(a + b for a, b in zip(positions[leader], rotate_xy(v, heading)))
                                  for n, v in event.offsets.items()})
            previous = waypoints[step - 2] if step > 1 else (0., 0.)
            dx, dy = (a - b for a, b in zip(waypoints[step - 1], previous))
            targets = {n: (p[0] + dx, p[1] + dy, p[2]) for n, p in positions.items()}
            check_wall_segments(((positions[n], p) for n, p in targets.items()), walls, wall_reference)
            positions = targets
        elif action == 'roles':
            leaders, followers = event.leaders, event.followers
        elif action == 'reshape':
            event = event_in_world(event, leg_course(waypoints, step))
            if len(leaders) != 1:
                raise ValueError('Formation changes require one active leader; use role_changes first')
            if set(event.offsets) != set(followers):
                raise ValueError('Formation change offsets must match active followers')
            leader = next(iter(leaders))
            anchor = positions[leader]
            start = {n: tuple(a - b for a, b in zip(positions[n], anchor)) for n in followers}
            batches = plan_batches(leader, start, event)
            segments = (s for batch in batches for s in batch.segments)
            check_wall_segments(((tuple(a + b for a, b in zip(anchor, s.start)),
                                  tuple(a + b for a, b in zip(anchor, s.end))) for s in segments),
                                walls, wall_reference)
            positions.update({n: tuple(a + b for a, b in zip(anchor, v)) for n, v in event.offsets.items()})
        elif action == 'path':
            leader = next(iter(leaders))
            anchor = positions[leader]
            origin = waypoints[step - 1]
            end = event.end_waypoint(len(waypoints))
            points = [(anchor[0] + p[0] - origin[0], anchor[1] + p[1] - origin[1])
                      for p in waypoints[step - 1:end]]
            path = ColumnPath(points, event.offsets, radius, anchor[2])
            path.preflight(leader, reference, walls, wall_reference)
            positions = {n: r[0] for n, r in path.references(leader, path.length, 0.).items()}

def validate_control_defaults(data):
    keys = ('leader_speed', 'follower_speed_limit', 'kp', 'kd',
            'max_accel', 'yaw_kp', 'max_yaw_rate', 'max_yaw_accel')
    mapping(data, 'control.yaml', keys)
    if any(type(value) not in (int, float) or not math.isfinite(value)
           for value in data.values()):
        raise ValueError('Controller settings must be finite numbers')
    return data
