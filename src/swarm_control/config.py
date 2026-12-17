"""Read YAML and CLI settings. Validation runs once, before a mission starts."""
import argparse
from dataclasses import dataclass
from pathlib import Path
import math
import yaml

from .validation import validate_mission, validate_control_defaults


@dataclass(frozen=True)
class MissionConfig:
    origins: dict
    leaders: tuple
    followers: dict
    route: dict
    role_changes: tuple
    formation_changes: tuple
    min_separation: float
    min_spawn_spacing: float
    reference_clearance: float
    path_corner_radius: float
    walls: tuple
    wall_reference: float
    speeds: dict
    steps: tuple

    @property
    def names(self):
        return tuple(self.origins)

    # The trajectory math uses consecutive indices; the YAML itself stays named.
    @property
    def waypoints(self):
        return tuple(self.route.values())

    @property
    def waypoint_names(self):
        return tuple(self.route)


class UniqueLoader(yaml.SafeLoader):
    pass


def _mapping(loader, node):
    result = {}
    for key_node, value_node in node.value:
        key = loader.construct_object(key_node, deep=True)
        if key in result:
            raise ValueError(f'Duplicate YAML key: {key!r}')
        result[key] = loader.construct_object(value_node, deep=True)
    return result


UniqueLoader.add_constructor(yaml.resolver.BaseResolver.DEFAULT_MAPPING_TAG, _mapping)


def read_mission(path):
    return yaml.load(Path(path).read_text(), Loader=UniqueLoader)


def load_config(world_path, mission_path):
    world = yaml.load(Path(world_path).read_text(), Loader=UniqueLoader)
    return MissionConfig(**validate_mission(world, read_mission(mission_path)))


CONTROL_DEFAULTS = {
    'leader_speed': .4,
    'follower_speed_limit': 1.,
    'kp': 1.5,
    'kd': .15,
    'max_accel': 2.5,
    'yaw_kp': 1.1,
    'max_yaw_rate': .75,
    'max_yaw_accel': 1.8,
}


def parser(use_defaults=True):
    p = argparse.ArgumentParser(description='Velocity feedforward leader-follower for Gazebo')
    for key, value in CONTROL_DEFAULTS.items():
        p.add_argument('--' + key.replace('_', '-'), type=float,
                       default=value if use_defaults else argparse.SUPPRESS)
    p.add_argument('--control', help='YAML file with CLI controller defaults')
    p.add_argument('--formation', default='config/missions/one_leader.yaml')
    p.add_argument('--world', default='simulation/worlds/wide.yaml',
                   help='Must match the world selected by scripts/start.sh')
    p.add_argument('--no-metrics', action='store_true', help='Disable experiment recording and reports')
    p.add_argument('--metrics-dir', help='Override the output directory for this experiment')
    p.add_argument('--auto-land', type=float, metavar='SECONDS',
                   help='Land automatically after holding for this many seconds (default: wait for Enter)')
    p.add_argument('--check', action='store_true', help='Validate config without ROS')
    return p


def resolve_settings(args, config, control):
    # CLI wins over mission speeds; global defaults are the fallback.
    values = {**CONTROL_DEFAULTS, **control}
    for key, argument in [('flight', 'leader_speed'), ('follower_limit', 'follower_speed_limit')]:
        if key in config.speeds:
            values[argument] = config.speeds[key]
    return argparse.Namespace(**{**values, **vars(args)})


def parse_configuration(argv):
    p = parser(use_defaults=False)
    args = p.parse_args(argv)
    try:
        control = validate_control_defaults(read_mission(args.control)) if args.control else {}
        config = load_config(args.world, args.formation)
        args = resolve_settings(args, config, control)
    except (OSError, ValueError, TypeError, KeyError, AttributeError, yaml.YAMLError) as exc:
        p.error(str(exc))
    validate_args(p, args)
    return args, config


def validate_args(p, args):
    if args.auto_land is not None and (not math.isfinite(args.auto_land) or args.auto_land < 0):
        p.error('auto-land must be a finite nonnegative duration')
    if not (0.05 <= args.leader_speed <= 0.8):
        p.error('leader-speed must be 0.05..0.8 m/s for this open-space experiment')
    if args.follower_speed_limit < 1.4 * args.leader_speed:
        p.error('follower-speed-limit should be >= 1.4 * leader-speed')
    if not (0.1 <= args.kp <= 3.0 and 0 <= args.kd <= 1.0):
        p.error('kp must be 0.1..3.0, kd 0..1.0')
    if not (0.2 <= args.max_accel <= 5.0):
        p.error('max-accel must be 0.2..5.0')
    if not (0.05 <= args.yaw_kp <= 1.8):
        p.error('yaw-kp must be 0.05..1.8')
    if not (0.08 <= args.max_yaw_rate <= 1.2):
        p.error('max-yaw-rate must be 0.08..1.2 rad/s')
    if not (0.1 <= args.max_yaw_accel <= 3.0):
        p.error('max-yaw-accel must be 0.1..3.0 rad/s²')

    if not math.isfinite(args.follower_speed_limit):
        p.error('follower-speed-limit must be finite')


