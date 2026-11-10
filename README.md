# Autonomous Drone Surveillance System

A drone that takes off on command, flies the fastest route through a city to a person whose GPS position it knows, picks that person out from a crowd, and follows them at a fixed distance. When the person stops, it circles them. When it loses them, it searches.

Simulation first, then an NVIDIA Jetson on a real x500.

**Stack:** PX4 v1.17 · Gazebo Harmonic · ROS 2 Jazzy · x500 with 3-axis gimbal camera and depth camera

## Status

| Phase | | |
|---|---|---|
| 0 | Clean-up and PX4 baseline | ✅ |
| 1 | City world, keyboard-driven target, simulated phone GPS, distractor people, gimbal | ✅ |
| 2 | Mission state machine: take off → transit → follow ⇄ circle → lost → search → return | ✅ |
| 3 | Map-aware, minimum-time path planning plus depth-camera obstacle avoidance | ✅ |
| 4 | Camera perception: YOLO person detection, GPS-gated target selection, re-identification | ✅ |
| 5 | Obstacle-aware follow and circle positions | ✅ |
| 6 | Lost-target handling and safety | ✅ |
| 7 | Localhost dashboard and evaluation scenarios | ✅ |

Design and requirements: [docs/design/human_follow_design.md](docs/design/human_follow_design.md)

## Layout

```
Autonomous_Stack/
├── src/
│   ├── follow_sim/            simulation scenario
│   │   ├── config/
│   │   │   ├── city_map.yaml  buildings, spawns, people
│   │   │   └── bridge.yaml    ROS <-> Gazebo topics
│   │   ├── follow_sim/        teleop, GPS sim, world generator
│   │   ├── launch/            sim.launch.py
│   │   ├── models/
│   │   │   ├── x500_follow/   drone: gimbal + depth camera
│   │   │   ├── follow_gimbal/ 3-axis gimbal camera
│   │   │   ├── target_human/  person you drive
│   │   │   ├── pedestrian/    scripted walkers
│   │   │   └── casual_female/ distractor person
│   │   ├── worlds/            city_block.sdf (generated)
│   │   └── test/
│   ├── follow_mission/        mission + planning (C++)
│   │   ├── include/           map, planner, depth mapper, motion
│   │   ├── src/               mission_manager.cpp + planning lib
│   │   └── test/
│   ├── follow_perception/     find the right person (camera + GPS)
│   ├── follow_dashboard/      localhost web dashboard
│   ├── follow_msgs/           TargetState, MissionState, Tracks
│   ├── control_node/          PX4 heartbeat, setpoints, commands
│   ├── px4_msgs/              PX4 v1.17 messages
│   └── launch/                legacy single-vehicle launch
├── tools/                     live checks and helpers
├── docs/
│   ├── design/                design and requirements
│   └── evaluation/            scored results (results.md)
└── README.md
```

## Prerequisites

- Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic, `ros-jazzy-ros-gz`
- PX4-Autopilot v1.17 at `~/PX4-Autopilot`, built with `make px4_sitl`
- `MicroXRCEAgent` on the PATH
- Perception environment (PyTorch + YOLO, about 6 GB): `tools/setup_perception.sh`

## Build and run

```bash
cd ~/Autonomous_Stack
colcon build --symlink-install
source install/setup.bash

# Gazebo + PX4 + perception + mission manager + teleop and camera windows
ros2 launch follow_sim sim.launch.py
```

In a second terminal (after the same `source`):

```bash
# take off and go to the human
ros2 service call /mission/start std_srvs/srv/Trigger

# come home and land
ros2 service call /mission/return std_srvs/srv/Trigger

# watch the flight stage
ros2 topic echo /mission/state --field state_name
```

Or open the dashboard at **http://localhost:8080** for live state, map, camera and Go / Return buttons. It shows the person's GPS position as soon as the simulation is up, before Go.

The **Add obstacle** and **Add 5** buttons drop random obstacles into the running simulation. The drone is not told about them: it has to see them with its depth camera. Add them in flight to put them on its route; before Go there is no route yet, so they land nearly at random. Red squares on the map are what the depth camera has actually seen.

Drive the human in the teleop window: `w`/`s` change speed, hold `a`/`d` to turn, space stops.

More detail: [src/follow_sim/README.md](src/follow_sim/README.md)

## Tests

```bash
# unit tests: geodesy, GPS noise statistics, teleop keys, obstacle placement
python3 -m pytest src/follow_sim/test

# unit tests: motion, map, planner, depth mapper
colcon test --packages-select follow_mission

# unit tests: projection, tracker, target selection
python3 -m pytest src/follow_perception/test

# live (simulation running): hover, camera, human drive, GPS error
python3 tools/check_phase1.py

# live checks: close human_teleop first
# planning checks: launch with perception:=false
python3 tools/check_phase2.py   # follow, circle, lost, return
python3 tools/check_phase3.py   # walls, corners, tower

# perception check: launch normally
python3 tools/check_phase4.py   # right person, look-alike
python3 tools/check_phase5.py   # running, zigzag, stop-go
python3 tools/check_phase6.py   # search, occupied pad, battery

# random obstacles added from the dashboard, avoided by depth camera: launch normally
python3 tools/check_obstacles.py

# failure drill: kills nodes in flight, restart afterwards
python3 tools/check_failsafe.py

# scored evaluation, writes docs/evaluation/results.md
python3 tools/evaluate.py --runs 3
```

## Third-party assets

- **Ultralytics YOLO** (person detection, installed by `tools/setup_perception.sh`, not stored in this repo): AGPL-3.0. A commercial Ultralytics licence is needed before distributing this in a closed-source product.
- `src/px4_msgs`: from [PX4/px4_msgs](https://github.com/PX4/px4_msgs) (BSD-3-Clause)
- `src/follow_sim/models/target_human` and `casual_female`: OpenRobotics "Walking person" and "Casual female" from [Gazebo Fuel](https://app.gazebosim.org/OpenRobotics)
- `src/follow_sim/models/pedestrian`: "actor" by Mingfei from [Gazebo Fuel](https://app.gazebosim.org/Mingfei/fuel/models/actor)
- `follow_gimbal` is derived from PX4's `gimbal` model (meshes loaded from PX4-Autopilot)

See each model's Fuel page for its licence.
