"""Read the mission from top to bottom: takeoff, route, events, hold and land."""
import math

from .formation import rebase_starts
from .course import event_in_world, leg_course, turn_course
from .world import HEIGHT, pre_turn, fly_world, STILL_SPEED
from .path import follow_path
from .movement import connect_and_arm, takeoff, hold, land, switch_roles, change_formation


class MissionController:
    def __init__(self, fleet):
        self.fleet = fleet
        self.phase = 'INITIALIZING'
        self.aborted = False
        self.path = None
        self.path_leader = None

    def mark_phase(self, phase):
        if phase != self.phase:
            print(f'MISSION STATE {self.phase} -> {phase}', flush=True)
            self.phase = phase
            if getattr(self.fleet, 'metrics', None):
                self.fleet.metrics.mark_phase(phase)

    def run(self):
        fleet = self.fleet
        connect_and_arm(fleet)
        self.mark_phase('TAKEOFF')
        takeoff(fleet)
        waypoints = fleet.config.waypoints
        starts = {name: (*agent.position[:2], HEIGHT)
                  for name, agent in fleet.leaders.items()}
        for action, step, event in fleet.config.steps:
            if action == 'leg':
                self._mark_waypoint(step)
                dx, dy = waypoints[step - 1]
                primary = next(iter(fleet.leaders))
                targets = {name: (p[0] + dx, p[1] + dy, p[2])
                           for name, p in starts.items()}
                current, target = fleet.leaders[primary].position, targets[primary]
                course = math.atan2(target[1] - current[1], target[0] - current[0])
                self.mark_phase('SETTLING')
                if event is None:
                    pre_turn(fleet, course)
                else:
                    previous = leg_course(waypoints, max(event.after_waypoint, step - 2))
                    turn_course(fleet, event, previous, leg_course(waypoints, step - 1))
                print(f'WAYPOINT {fleet.config.waypoint_names[step - 1]} '
                      f'({step}/{len(waypoints)})', flush=True)
                self.mark_phase('FLIGHT')
                fly_world(fleet, targets)
            elif action == 'roles':
                self.mark_phase('ROLE_SWITCH')
                positions = switch_roles(fleet, event)
                starts = rebase_starts(positions, fleet.leaders, waypoints[step - 1])
            elif action == 'reshape':
                self.mark_phase('RECONFIGURING')
                course = leg_course(waypoints, step)
                change_formation(fleet, event_in_world(event, course))
                if event.frame == 'course':
                    print(f'COURSE FRAME active: {math.degrees(course):.1f} deg | '
                          f'local offsets={event.offsets}', flush=True)
            elif action == 'path':
                self.mark_phase('PATH')
                self.path, self.path_leader = follow_path(fleet, event, leg_course(waypoints, step))
                self._mark_waypoint(event.end_waypoint(len(waypoints)))
            elif action == 'leave_path':
                positions = self.leave_path()
                starts = rebase_starts(positions, fleet.leaders, waypoints[step - 1])
            elif action == 'leave_course':
                print('COURSE FRAME exited -> WORLD.', flush=True)

        self.mark_phase('HOLD')
        hold(fleet, self.path, self.path_leader)

    def _mark_waypoint(self, step):
        fleet = self.fleet
        if getattr(fleet, 'metrics', None):
            fleet.metrics.mark_waypoint(fleet.config.waypoint_names[step - 1])

    def leave_path(self):
        fleet = self.fleet
        fleet.safety.check()
        if self.path is None or fleet.max_speed() >= STILL_SPEED:
            raise RuntimeError('PATH exit requires a settled group')
        positions = {name: tuple(agent.position) for name, agent in fleet.agents.items()}
        fleet.formation.capture_offsets(positions)
        self.path = self.path_leader = None
        print('PATH FRAME exited -> WORLD. Measured offsets captured.', flush=True)
        return positions

    def cleanup(self):
        self.mark_phase('LANDING')
        try:
            complete = land(self.fleet)
            self.mark_phase('COMPLETE' if complete and not self.aborted else 'FAILED')
            return complete
        except BaseException:
            self.mark_phase('FAILED')
            raise
