#!/usr/bin/env python3
"""CLI and experiment lifecycle."""
from .config import parse_configuration


def main(argv=None):
    args, config = parse_configuration(argv)
    print_configuration(args, config)
    if args.check:
        print('Configuration OK (no ROS commands sent).')
        return 0
    return run_mission(args, config)


def print_configuration(args, cfg):
    print('Control backend: distributed')
    print('Leaders:', ', '.join(cfg.leaders))
    print('Followers:', cfg.followers)
    print('Relative waypoints:', cfg.route)
    print(f'Speeds: flight={args.leader_speed:g} m/s, follower_limit={args.follower_speed_limit:g} m/s, '
          f'PATH straight={cfg.speeds.get("path_straight", min(args.leader_speed,.4)):g} m/s, '
          f'PATH turn={cfg.speeds.get("path_turn", cfg.speeds.get("path_straight", min(args.leader_speed,.4))):g} m/s')
    print(f'Clearance: live={cfg.min_separation:g} m, spawn={cfg.min_spawn_spacing:g} m, reference={cfg.reference_clearance:g} m, wall_reference={cfg.wall_reference:g} m')
    def waypoint_label(step):
        return f'{step} ({cfg.waypoint_names[step-1]})'
    for event in cfg.role_changes:
        print(f'After waypoint {waypoint_label(event.after_waypoint)}: leaders={event.leaders}, followers={event.followers}')
    for event in cfg.formation_changes:
        print(f'After waypoint {waypoint_label(event.after_waypoint)}: reshape offsets={event.offsets}, order={event.order}, via={event.via}, speed={event.speed}, frame={event.frame} | until_waypoint={event.until_waypoint}')


def run_mission(args, cfg):
    import rclpy
    from .fleet import Fleet
    from .mission import MissionController
    from rclpy.signals import SignalHandlerOptions
    # Let Python raise KeyboardInterrupt before ROS invalidates its context.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    group = mission = metrics = None
    result = 0
    try:
        if args.no_metrics:
            args.metrics_dir = None
        else:
            try:
                from swarm_control.metrics import MissionMetrics
                metrics = MissionMetrics(args, cfg)
            except Exception as exc:
                print(f'Metrics disabled: {exc}', flush=True)
                args.metrics_dir = None
        group = Fleet(args, cfg, metrics)
        group.start_workers()
        mission = MissionController(group)
        mission.run()
    except KeyboardInterrupt:
        if mission:
            mission.aborted = True
        print('Interrupted; attempting landing.')
        result = 130
    except Exception as exc:
        if mission:
            mission.aborted = True
        print(f'Experiment stopped: {exc}')
        result = 1
    finally:
        try:
            if mission:
                if not mission.cleanup():
                    result = result or 1
        except KeyboardInterrupt:
            print('Cleanup interrupted; landing not confirmed.')
            result = 130
        except Exception as exc:
            print(f'Cleanup failed: {exc}')
            result = result or 1
        finally:
            if group:
                try:
                    group.close_workers()
                except Exception as exc:
                    print(f'Local controller cleanup failed: {exc}')
                    result = result or 1
                finally:
                    group.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
            if metrics:
                try:
                    metrics.close(result)
                    from tools.report import generate_report
                    generate_report(metrics.directory)
                except Exception as exc:
                    print(f'Metrics/report warning: {exc}', flush=True)
    return result


if __name__ == '__main__':
    raise SystemExit(main())
