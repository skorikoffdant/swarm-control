# Swarm Control

A distributed UAV formation control system developed at
Poznan University of Technology using ROS 2,
Aerostack2 and Gazebo Fortress.

## Demonstration

![Swarm formation control demonstration](media/demo.gif)

The demonstration shows dynamic role switching, formation
reconfiguration and coordinated flight through a narrow corridor.

## Features

- Distributed control of four UAVs
- Leader-follower coordination
- Dynamic leader and follower reassignment
- Formation reconfiguration with collision clearance checks
- WORLD, COURSE and PATH movement modes
- Local PD controllers with feedforward compensation
- Telemetry monitoring and safety mechanisms
- YAML-based mission configuration
- Experiment logging and performance analysis
- Automated controller parameter tuning

## Movement Modes

| Mode | Description |
|------|-------------|
| WORLD | Maintains formation offsets in the global coordinate frame. |
| COURSE | Rotates the formation according to the direction of movement. |
| PATH | Guides UAVs along a common trajectory while maintaining longitudinal spacing. |

## System Architecture

The system consists of a mission coordinator and independent
local controllers for each UAV.

The coordinator interprets mission configurations, manages
formation geometry and roles, and distributes reference commands.

Local controllers process telemetry and calculate velocity
and yaw commands, which are executed through Aerostack2.

## Technologies

- Python
- ROS 2 Humble
- Aerostack2
- Gazebo Fortress
- Docker
- YAML

## Getting Started

### Requirements

- Ubuntu 22.04
- Docker
- NVIDIA GPU with compatible drivers
- NVIDIA Container Toolkit

### Installation

```bash
git clone https://github.com/skorikoffdant/swarm-control.git
cd swarm-control

chmod +x scripts/*.sh launch/*.sh

./scripts/build.sh
```

### Running a Simulation

Start the container:

```bash
./scripts/start.sh
```

Validate a mission configuration:

```bash
./scripts/check.sh serpentine_roundtrip
```

Execute the mission:

```bash
./scripts/mission.sh serpentine_roundtrip
```

Press Enter after mission completion to initiate landing.

Stop the container:

```bash
./scripts/stop.sh
```

## Example Scenarios

```bash
./scripts/mission.sh one_leader
./scripts/mission.sh two_leaders
./scripts/mission.sh role_switch
./scripts/mission.sh square_to_line
./scripts/mission.sh course_demo
./scripts/mission.sh serpentine_roundtrip
```

## Project Structure

```text
swarm-control/
├── config/       Mission and controller configurations
├── docker/       Docker environment
├── launch/       Simulation initialization
├── licenses/     Third-party license notices
├── media/        Project demonstrations
├── scripts/      Execution and management scripts
├── simulation/   Gazebo and Aerostack2 configurations
├── src/          Formation control implementation
└── tools/        Experiment analysis and parameter tuning
```

## Authors

- Daniil Kavalevich
- Artsiom Kruk

Poznan University of Technology

Faculty of Automatic Control, Robotics and Electrical Engineering

## Acknowledgements

This project was developed using the [Aerostack2](https://github.com/aerostack2/aerostack2)
framework and its [Gazebo example project](https://github.com/aerostack2/project_gazebo).

Third-party copyright and license notices are preserved
in the source code and the `licenses/` directory.
