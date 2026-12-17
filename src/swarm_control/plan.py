"""Expand named route boundaries once, before either preflight or flight."""
from .formation import RoleChange, boundary_events


def compile_route(waypoints, role_changes, formation_changes):
    roles = {event.after_waypoint: event for event in role_changes}
    shapes = {event.after_waypoint: event for event in formation_changes}
    total = len(waypoints)
    steps = []
    course = None
    step = 1
    while step <= total:
        steps.append(('leg', step, course))
        exiting = course is not None and step == course.end_waypoint(total)
        if exiting:
            steps.append(('leave_course', step, None))
            course = None
        while True:
            jumped = False
            for event in boundary_events(roles.get(step), shapes.get(step), exiting):
                if isinstance(event, RoleChange):
                    steps.append(('roles', step, event))
                    continue
                steps.append(('reshape', step, event))
                if event.frame == 'course':
                    course = event
                elif event.frame == 'path':
                    steps.append(('path', step, event))
                    step = event.end_waypoint(total)
                    if step == total:
                        return tuple(steps)
                    steps.append(('leave_path', step, None))
                    exiting = jumped = True
                    break
            if not jumped:
                break
        step += 1
    return tuple(steps)
