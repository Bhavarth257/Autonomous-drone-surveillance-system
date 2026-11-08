# Autonomous Drone Surveillance System

A drone that takes off on command, flies the fastest route through a city to a person whose GPS position it knows, picks that person out from a crowd, and follows them at a fixed distance. When the person stops, it circles them. When it loses them, it searches.

Simulation first, then an NVIDIA Jetson on a real x500.

**Stack:** PX4 v1.17 · Gazebo Harmonic · ROS 2 Jazzy · x500 with 3-axis gimbal camera and depth camera

## Status

| Phase | | |
|---|---|---|
| 0 | Clean-up and PX4 baseline | ✅ |
| 1 | City world, keyboard-driven target, simulated phone GPS, distractor people, gimbal | ✅ |
| 2 | Mission state machine: take off → transit → follow ⇄ circle → lost → search → return | ✅ built, final check pending |
| 3 | Map-aware, minimum-time path planning plus depth-camera obstacle avoidance | ⏳ |
| 4 | Camera perception: YOLO person detection, GPS-gated target selection, re-identification | ⏳ |
| 5 | Obstacle-aware follow and circle positions | ⏳ |
| 6 | Lost-target handling and safety | ⏳ |
| 7 | Localhost dashboard and evaluation scenarios | ⏳ |

Design and requirements: [docs/design/human_follow_design.md](docs/design/human_follow_design.md)

## Layout

```
src/
  follow_sim/        Gazebo world (generated from config/city_map.yaml), drone + gimbal model,
                     target human with keyboard teleop, phone-GPS simulator, distractor people
  follow_mission/    Mission state machine (C++)
  follow_msgs/       Messages: TargetState, MissionState
  control_node/      Setpoint forwarding with PX4 offboard heartbeat and hover failsafe; vehicle commands
  hawkeye/           YOLOv8 person detection + IMM tracking (Phase 4)
  target_estimator/  Pixel detection → 3D position (Phase 4)
  px4_msgs/          PX4 v1.17 message definitions
  launch/            Legacy single-vehicle launch
tools/               Live acceptance checks and helpers
docs/                Design documents
```

## Prerequisites

- Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic, `ros-jazzy-ros-gz`
- PX4-Autopilot v1.17 at `~/PX4-Autopilot`, built with `make px4_sitl`
- `MicroXRCEAgent` on the PATH

## Build and run

```bash
cd ~/Autonomous_Stack
colcon build --symlink-install
source install/setup.bash

ros2 launch follow_sim sim.launch.py          # Gazebo + PX4 + bridges + mission manager + teleop window
```

In a second terminal (after the same `source`):

```bash
ros2 service call /mission/start  std_srvs/srv/Trigger   # take off and go to the human
ros2 service call /mission/return std_srvs/srv/Trigger   # come home and land
ros2 topic echo /mission/state --field state_name
```

Drive the human in the teleop window: `w`/`s` change speed, hold `a`/`d` to turn, space stops.

More detail: [src/follow_sim/README.md](src/follow_sim/README.md)

## Tests

```bash
python3 -m pytest src/follow_sim/test                  # geodesy, GPS noise statistics, teleop keys
colcon test --packages-select follow_mission           # motion and geometry unit tests
python3 tools/check_phase1.py                          # live: hover, camera, human drive, GPS error
python3 tools/check_phase2.py                          # live: full mission (close human_teleop first)
```

## Third-party assets

- `src/px4_msgs`: from [PX4/px4_msgs](https://github.com/PX4/px4_msgs) (BSD-3-Clause)
- `src/follow_sim/models/target_human` and `casual_female`: OpenRobotics "Walking person" and "Casual female" from [Gazebo Fuel](https://app.gazebosim.org/OpenRobotics)
- `src/follow_sim/models/pedestrian`: "actor" by Mingfei from [Gazebo Fuel](https://app.gazebosim.org/Mingfei/fuel/models/actor)
- `follow_gimbal` is derived from PX4's `gimbal` model (meshes loaded from PX4-Autopilot)

See each model's Fuel page for its licence.
