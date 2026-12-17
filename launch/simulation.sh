#!/usr/bin/env bash
# Runs inside the container. Every ROS launch is isolated in a tmux session.
set -eo pipefail
source /opt/ros/humble/setup.bash
set -u
: "${SWARM_WORLD_FILE:?}" "${SWARM_MISSION_FILE:?}" "${SWARM_LOG_DIR:?}" "${SWARM_SCENARIO:?}"
[[ ! -e /tmp/swarm_sim_active && ! -e /tmp/swarm_ready && ! -e /tmp/swarm_restart_incomplete ]] || { echo 'Reset required before launch'; exit 1; }
if tmux list-sessions >/dev/null 2>&1; then echo 'Unexpected tmux sessions; reset required'; exit 1; fi
mkdir -p "$SWARM_LOG_DIR"
# Detect the DDS initialization hang before starting the simulator (Humble).
if ! timeout -k 2s 12s python3 -u -c 'import rclpy; print("Initializing ROS"); rclpy.init(); print("Creating node"); n=rclpy.create_node("swarm_dds_probe"); n.destroy_node(); rclpy.shutdown(); print("ROS node OK")' 2>&1 | tee "$SWARM_LOG_DIR/dds.log"; then
  echo 'ROS initialization failed. Check dds.log and Docker IPC/DDS settings.' >&2
  exit 1
fi
{
  printf 'ROS_DISTRO=%s\nROS_DOMAIN_ID=%s\nIGN_PARTITION=%s\nFASTDDS_BUILTIN_TRANSPORTS=%s\n' "${ROS_DISTRO:-}" "${ROS_DOMAIN_ID:-}" "${IGN_PARTITION:-}" "${FASTDDS_BUILTIN_TRANSPORTS:-}"
  dpkg-query -W 'ros-humble-as2-*' 'ros-humble-rmw-fastrtps*' 'ignition-fortress' || true
} > "$SWARM_LOG_DIR/environment.log" 2>&1
mapfile -t drones < <(python3 -c 'import sys,yaml; print("\n".join(d["model_name"] for d in yaml.safe_load(open(sys.argv[1]))["drones"]))' "$SWARM_WORLD_FILE")
[[ ${#drones[@]} -gt 0 ]] || { echo 'No drones in world'; exit 1; }
for n in "${drones[@]}"; do [[ $n =~ ^[A-Za-z][A-Za-z0-9_]*$ ]] || exit 1; done
# Shell-quote each argument; logs are not dependent on a running tmux client.
launch() {
  local name=$1 log cmd; shift
  log="$SWARM_LOG_DIR/$name.log"
  printf -v cmd '%q ' "$@"
  printf -v log '%q' "$log"
  tmux new-session -d -s "$name" -c "$PWD" "exec $cmd >> $log 2>&1"
}
# Mark the simulation as active before launching the first long-lived process.
printf '%s\n' "$SWARM_SCENARIO" > /tmp/swarm_scenario
printf '%s\n' "$SWARM_LOG_DIR" > /tmp/swarm_log_dir
touch /tmp/swarm_sim_active
launch gazebo ros2 launch as2_gazebo_assets launch_simulation.py use_sim_time:=true headless:=true "simulation_config_file:=$SWARM_WORLD_FILE"
for n in "${drones[@]}"; do
  launch "${n}_platform" ros2 launch as2_platform_gazebo platform_gazebo_launch.py "namespace:=$n" platform_config_file:=simulation/as2/platform.yaml "simulation_config_file:=$SWARM_WORLD_FILE"
  launch "${n}_state" ros2 launch as2_state_estimator state_estimator_launch.py "namespace:=$n" config_file:=simulation/as2/platform.yaml
  launch "${n}_controller" ros2 launch as2_motion_controller controller_launch.py "namespace:=$n" config_file:=simulation/as2/platform.yaml plugin_name:=pid_speed_controller plugin_config_file:=simulation/as2/pid.yaml
  launch "${n}_behaviors" ros2 launch as2_behaviors_motion motion_behaviors_launch.py "namespace:=$n" config_file:=simulation/as2/platform.yaml
  launch "${n}_trajectory" ros2 launch as2_behaviors_trajectory_generation generate_polynomial_trajectory_behavior_launch.py "namespace:=$n" config_file:=simulation/as2/platform.yaml
 done
# Wait for physics, fresh telemetry and required ROS interfaces, rather than a fixed sleep.
timeout -k 3s 125s python3 -m tools.readiness --world "$SWARM_WORLD_FILE" --timeout 115 | tee "$SWARM_LOG_DIR/readiness.log"
if [[ $SWARM_WALLS == 1 ]]; then
  python3 -m tools.spawn_corridor --formation "$SWARM_MISSION_FILE" | tee "$SWARM_LOG_DIR/corridor.log"
  timeout -k 2s 15s ign model --list | tee "$SWARM_LOG_DIR/models.log"
  grep -qw swarm_control_corridor "$SWARM_LOG_DIR/models.log" || { echo 'Corridor not visible in model list'; exit 1; }
fi
if [[ $SWARM_GUI == 1 ]]; then
  launch gazebo_gui ign gazebo -g
  sleep 2
  if ! tmux has-session -t '=gazebo_gui' 2>/dev/null; then
    echo 'Gazebo GUI exited. Inspect gazebo_gui.log or retry with SWARM_HEADLESS=1.' >&2
    exit 1
  fi
fi
# Store readiness only after wall insertion, if requested.
touch /tmp/swarm_ready
