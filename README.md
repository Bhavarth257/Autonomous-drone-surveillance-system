# Autonomous Search-and-Rescue Drone

A person who needs help shares their GPS location by choice. On one command, the drone takes off, flies to them around buildings, confirms the right person with its camera, and stays with them until it is told to come home.

Everything runs in simulation today. An NVIDIA Jetson on a real x500 is the planned next step.

**Stack:** PX4 v1.17 · Gazebo Harmonic · ROS 2 Jazzy · x500 with a 3-axis gimbal camera and a depth camera

![Dashboard while the drone circles a person it has confirmed with its camera](docs/images/dashboard.png)

## Contents

- [What a mission looks like](#what-a-mission-looks-like)
- [Quick start](#quick-start)
- [Architecture](#architecture)
- [ROS graph](#ros-graph)
- [Mission state machine](#mission-state-machine)
- [How each part works](#how-each-part-works)
- [The simulated world](#the-simulated-world)
- [Repository layout](#repository-layout)
- [Tests and evaluation](#tests-and-evaluation)
- [Known limits](#known-limits)
- [Third-party assets](#third-party-assets)

## What a mission looks like

1. The person's GPS position appears on the dashboard as soon as the simulation is up.
2. **Go:** the drone takes off and plans the fastest route to them, around or over buildings.
3. **On the way:** its depth camera finds anything that is not on the map, and it replans around it.
4. **On arrival:** the camera picks out the person whose movement matches the GPS, even among look-alikes.
5. **With the person:** it follows at 6 m, and circles them when they stop.
6. **If it loses them:** after 15 s it flies an expanding search spiral above the rooftops.
7. **Return home**, or a low battery: it flies back, checks that nobody is on the pad, and lands.

## Quick start

### Prerequisites

- Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic, `ros-jazzy-ros-gz`
- PX4-Autopilot v1.17 at `~/PX4-Autopilot`, built with `make px4_sitl`
- `MicroXRCEAgent` on the `PATH`
- Perception environment (PyTorch and YOLO, about 6 GB): `tools/setup_perception.sh`

### Build and run

```bash
cd ~/Autonomous_Stack
colcon build --symlink-install
source install/setup.bash
ros2 launch follow_sim sim.launch.py
```

This starts Gazebo, PX4, perception, the mission manager, the dashboard, and windows for the keyboard and the camera.

Options go on the end of the launch command, written as `name:=value`. These are the defaults:

```text
Windows
  gui:=true                    Gazebo window
  teleop:=true                 terminal for driving the person
  camera:=true                 live camera view
  qgc:=false                   QGroundControl

System
  perception:=true             false flies on simulator ground truth, to test planning alone
  mission:=true                mission manager
  dashboard:=true              web dashboard
  dashboard_port:=8080         dashboard port

Paths
  px4_dir:=~/PX4-Autopilot     where PX4 is installed
```

Common combinations:

```bash
# Before running the check scripts: no keyboard window
ros2 launch follow_sim sim.launch.py teleop:=false

# Test planning only, without the camera or YOLO
ros2 launch follow_sim sim.launch.py teleop:=false perception:=false

# No windows at all
ros2 launch follow_sim sim.launch.py gui:=false teleop:=false camera:=false
```

### Fly a mission

Open **http://localhost:8080**. If **Go** answers "no target position", perception is still loading, so try again in a few seconds.

| Dashboard control | What it does |
|---|---|
| **Go** | Take off and go to the person |
| **Return home** | Fly back and land |
| **Add obstacle**, **Add 5** | Drop random obstacles into the simulation. The drone is not told where they are |
| **Clear obstacles** | Remove them. The drone forgets what it saw within 30 s |
| **Follow view** | Zoom the map onto the drone |

Add obstacles after Go to put them on the drone's route. Before Go there is no route yet, so they land almost at random.

The dashboard binds to localhost only and has no login.

Without the dashboard:

```bash
ros2 service call /mission/start std_srvs/srv/Trigger
ros2 service call /mission/return std_srvs/srv/Trigger
ros2 topic echo /mission/state --field state_name
```

Drive the person in the teleop window:

| Key | Action |
|---|---|
| `w` / `s` | Walk faster / slower |
| `a` / `d` | Turn while held |
| `q` / `e` | Side-step while held |
| `space` / `x` | Stop |

## Architecture

The system has four layers. Gazebo and PX4 stand in for the real aircraft, and everything above them talks only over ROS 2, so the upper layers should carry over to the Jetson largely unchanged.

```mermaid
flowchart TB
    subgraph UI["Operator"]
        DASH["dashboard_node<br/>localhost web page"]
        TELEOP["human_teleop<br/>drives the person"]
    end

    subgraph AUTONOMY["Autonomy"]
        PERC["perception_node<br/>YOLO, tracker, GPS-matched lock"]
        MM["mission_manager<br/>state machine, planner, depth map"]
    end

    subgraph CONTROL["Flight interface"]
        FC["flight_control_node<br/>setpoints, offboard heartbeat"]
        CMD["command_node<br/>arm, offboard, land"]
    end

    subgraph SIM["Simulated world (replaced by hardware later)"]
        GZ["Gazebo Harmonic<br/>city, people, x500 cameras"]
        PX4["PX4 SITL v1.17<br/>flight controller"]
        GPS["target_gps_sim<br/>the person's phone GPS"]
        SPAWN["obstacle_spawner<br/>random obstacles"]
    end

    GZ -- "camera images" --> PERC
    GZ -- "depth images" --> MM
    GPS -- "/target/gps" --> PERC
    PERC -- "/target/estimate" --> MM
    MM -- "/control/trajectory, 20 Hz" --> FC
    MM -- "/command/*" --> CMD
    FC -- "setpoints, uXRCE-DDS" --> PX4
    CMD -- "vehicle commands" --> PX4
    PX4 -- "position, attitude, status" --> MM
    PX4 <--> GZ
    DASH -- "/mission/start, /mission/return" --> MM
    DASH -- "/sim/obstacles/add" --> SPAWN
    SPAWN -- "adds models" --> GZ
    TELEOP -- "velocity commands" --> GZ
```

`obstacle_spawner` never talks to `mission_manager`. The drone can only learn about added obstacles through its depth camera, which is the point of the feature.

## ROS graph

This is the real graph, captured from the running system with the default launch. Ellipses are nodes and boxes are topics, like the Nodes/Topics view in `rqt_graph`.

[![ROS graph of nodes and topics](docs/images/ros_graph.svg)](docs/images/ros_graph.svg)

Blue is simulation, orange is mission and flight control, green is perception, and purple is the dashboard. PX4 has no ROS node of its own: its topics arrive through MicroXRCEAgent. Topics with nobody on the other end are hidden, as are the camera viewer and control inputs this mission does not use.

To see it live, with the simulation running:

```bash
source install/setup.bash
rqt_graph
```

Choose **Nodes/Topics (all)** in the drop-down. Untick **Dead sinks** and **Leaf topics** to include topics with nobody on the other end, such as those going to PX4. Expect far more clutter than the image above.

### Nodes

| Node | Package | Language | Job |
|---|---|---|---|
| `mission_manager` | `follow_mission` | C++ | State machine, path planning, depth obstacle map, gimbal aim, 20 Hz setpoints |
| `perception_node` | `follow_perception` | Python | Finds people and decides which one is the target |
| `flight_control_node` | `control_node` | C++ | Forwards setpoints to PX4 and keeps the offboard heartbeat alive |
| `command_node` | `control_node` | C++ | Arm, offboard mode, land |
| `dashboard_node` | `follow_dashboard` | Python | Web page, using the standard library only |
| `target_gps_sim` | `follow_sim` | Python | Simulated phone GPS with realistic error |
| `obstacle_spawner` | `follow_sim` | Python | Adds and removes random obstacles (simulation only) |
| `human_teleop` | `follow_sim` | Python | Keyboard control of the person |
| `pedestrian_driver` | `follow_sim` | Python | Walks the distractor people |
| `gz_bridge`, `gz_walker_bridge` | `ros_gz_bridge` | C++ | Gazebo to ROS topics |

### Main topics and services

| Name | Type | Meaning |
|---|---|---|
| `/target/gps` | `sensor_msgs/NavSatFix` | The person's shared location, 1 Hz |
| `/target/estimate` | `follow_msgs/TargetState` | Best target position, 20 Hz: GPS until the camera locks on, then the camera |
| `/perception/tracks` | `follow_msgs/TrackArray` | Everyone the camera can see |
| `/mission/state` | `follow_msgs/MissionState` | Current stage, target and setpoint, 10 Hz |
| `/mission/path` | `nav_msgs/Path` | Current planned route |
| `/mission/sensed_obstacles` | `geometry_msgs/PoseArray` | What the depth camera has added to the map, 2 Hz |
| `/control/trajectory` | `px4_msgs/TrajectorySetpoint` | Position, velocity and yaw setpoints, 20 Hz |
| `/follow/depth_cam/depth_image` | `sensor_msgs/Image` | Depth, 640×480, 15 Hz |
| `/follow/tracking_cam/image` | `sensor_msgs/Image` | Gimbal camera, 1280×720, 30 Hz |
| `/sim/obstacles` | `std_msgs/String` | Added obstacles, as JSON. For display and checks only |
| `/mission/start`, `/mission/return` | `std_srvs/Trigger` | Start and end a mission |
| `/sim/obstacles/add`, `/sim/obstacles/clear` | `std_srvs/Trigger` | Add one obstacle, remove all |

## Mission state machine

```mermaid
stateDiagram-v2
    [*] --> IDLE
    IDLE --> TAKEOFF: Go
    TAKEOFF --> TRANSIT: at 5 m
    TAKEOFF --> IDLE: arming failed
    TRANSIT --> ACQUIRE: at GPS position, no lock yet
    TRANSIT --> FOLLOW: at follow distance, locked
    TRANSIT --> LOST: GPS stale
    ACQUIRE --> FOLLOW: camera locked
    ACQUIRE --> SEARCH: no lock for 15 s
    ACQUIRE --> LOST: GPS stale
    FOLLOW --> ORBIT: person stopped for 2 s
    ORBIT --> FOLLOW: person moving
    FOLLOW --> LOST: no lock for 1 s
    ORBIT --> LOST: no lock for 1 s
    LOST --> FOLLOW: reacquired
    LOST --> SEARCH: lost for 15 s
    SEARCH --> TRANSIT: found
    RETURN --> LANDING: over the pad
    LANDING --> IDLE: landed and disarmed
```

Return home, or a battery at 30 %, moves any flying stage to `RETURN`. If PX4 leaves offboard mode, the mission goes straight to `IDLE` and does not fight the autopilot.

`TRANSIT` only needs GPS. `FOLLOW` and `ORBIT` need the camera, so the drone never settles on someone it has not confirmed.

## How each part works

### Path planning

- **Map:** buildings come from `city_map.yaml` on a 3D grid with 2 m cells. Each is padded by 4 m at the sides and 3 m above the roof. The drone flies between 3 m and 60 m.
- **Route:** A\* minimises flight time, so climbing over a low building competes fairly with going around a tall one. The result is shortened to straight line-of-sight legs.
- **Following the route:** a point 4 m ahead on the path pulls the drone along. It slows for each corner, because taking a right angle at full speed overshoots by more than the safety margin.
- **Speed:** up to 6 m/s below the rooftops, so the depth camera can always stop it in time, and 8 m/s above them.
- **Replanning:** every 5 s, whenever the path ahead is blocked, or when the goal moves. If the block is within braking distance, it holds position until a new path arrives.
- **Inside a safety zone:** if a margin or a new detection ends up around the drone, it leaves by the nearest edge and cannot go back in.

### Depth-camera obstacle avoidance

Each depth frame is projected into the map (`depth_mapper`). Anything that is not a known building and is above 2.2 m, clear of people's heads, is marked occupied with a 4 m margin. Marks last 30 s and are refreshed while the obstacle stays in view. The camera sees 18 m ahead, and the drone turns to face its direction of travel in transit and on the way home.

### Finding the right person

1. YOLOv8n detects people at 12 Hz.
2. Each detection is projected to a ground position using the camera pose.
3. A Kalman multi-person tracker follows them over time.
4. Each GPS fix scores every track on two things: how close it is, and how similarly it has moved over the last 5 s. GPS drift cancels out in the movement test, so someone walking elsewhere cannot match, however close they stand or however alike they look.
5. A lock needs one clear winner and is never guessed. Sudden GPS jumps are held out, and a colour fingerprint can veto a candidate when re-acquiring.

### Safety behaviours

| Situation | Response |
|---|---|
| Mission manager stalls for 500 ms | `flight_control_node` holds a hover |
| Offboard link lost | PX4 flies home by itself at the tallest building + 6 m |
| Battery at 30 % | Returns home, and refuses to start at or below that |
| Someone on the pad | Stops 8 m short, looks, and holds until the pad is clear for 2 s |
| No clear standoff point | Picks another bearing, keeping a clear camera view of the person |

### Coordinate frames

ROS and PX4 code uses NED relative to the pad (x north, y east, z down). Gazebo and `city_map.yaml` use ENU (x east, y north, z up). The conversions happen where data enters the system, so a map point at `x: 150, y: 5` is north 5, east 150 in the mission code.

## The simulated world

- **City:** 30 buildings, 6 to 40 m tall, on a 44 m grid, in [`city_map.yaml`](src/follow_sim/config/city_map.yaml). After editing, run `ros2 run follow_sim gen_world`.
- **Unmapped tower:** a tall cylinder that exists in the world but not on the map, so only the depth camera can find it.
- **People:** the target you drive, a look-alike with the same appearance, and six other distractors.
- **GPS:** 1 Hz, about 3 m of drifting error, with 6 to 12 m jumps roughly every two minutes.

More detail is in [`src/follow_sim/README.md`](src/follow_sim/README.md).

![Dashboard in transit: the planned route with an added obstacle on it, and the unmapped tower in the camera](docs/images/dashboard_transit.png)

## Repository layout

```
Autonomous_Stack/
├── src/
│   ├── follow_sim/            simulation scenario
│   │   ├── config/
│   │   │   ├── city_map.yaml  buildings, spawns, people
│   │   │   └── bridge.yaml    ROS <-> Gazebo topics
│   │   ├── follow_sim/        teleop, GPS sim, obstacle spawner, world generator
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
│   ├── follow_msgs/           TargetState, Track, TrackArray, MissionState
│   ├── control_node/          PX4 heartbeat, setpoints, commands
│   ├── px4_msgs/              PX4 v1.17 messages
│   └── launch/                legacy single-vehicle launch
├── tools/                     live checks, scored evaluation, helpers
├── docs/
│   ├── design/                design and requirements
│   ├── evaluation/            scored results (results.md)
│   └── images/                README images
└── README.md
```

## Tests and evaluation

Unit tests:

```bash
python3 -m pytest src/follow_sim/test src/follow_dashboard/test
~/.venvs/follow_perception/bin/python -m pytest src/follow_perception/test
colcon test --packages-select follow_mission
```

Live checks need the simulation running. **Close `human_teleop` first**, or launch with `teleop:=false`.

| Command | Launch with | Checks |
|---|---|---|
| `tools/check_phase1.py` | defaults | Hover, camera, driving the person, GPS error |
| `tools/check_phase2.py` | `perception:=false` | Follow, orbit, lost, return |
| `tools/check_phase3.py` | `perception:=false` | Walls, corners, the tower |
| `tools/check_phase4.py` | defaults | Right person, look-alike |
| `tools/check_phase5.py` | defaults | Running, zigzag, stop-go |
| `tools/check_phase6.py` | defaults | Search, occupied pad, battery |
| `tools/check_obstacles.py` | defaults | Random obstacles added in flight |
| `tools/check_failsafe.py` | defaults | Kills nodes in flight. Restart afterwards |
| `tools/evaluate.py --runs 3` | `teleop:=false` | Scored evaluation, rewrites `docs/evaluation/results.md` |

Latest scored evaluation, from 3 complete missions judged on simulator ground truth ([full results](docs/evaluation/results.md)):

| Measure | Result |
|---|---|
| Wrong person followed | 0 % |
| Closest pass to any obstacle | 3.34 m (target at least 1.5 m) |
| Flight time vs planned optimum | 1.14× |
| Follow distance error, mean per scenario | 0.39 to 0.86 m |
| Take-off complete to camera lock | 31.6 s |
| Re-finding a person who reappears | 7.0 s |
| Landing error from pad centre | 0.10 m |

## Known limits

- **Simulated data only.** People, camera, GPS and battery are all simulated, and real footage will behave differently.
- **Camera lock is not yet reliable after some moves.** One run kept the lock for only 6.4 % of a walk round a corner, and one re-lock timed out at 70 s. Neither is explained yet.
- **Side blind spot.** While following or circling, the depth camera faces the person, so an obstacle off to the side may go unseen.
- **Dashboard has no login.** It is safe only while bound to localhost.
- **Jetson port not started.** A TensorRT detector path is planned but not built.

Design and requirements are in [`docs/design/human_follow_design.md`](docs/design/human_follow_design.md).

## Third-party assets

- **Ultralytics YOLO** (person detection, installed by `tools/setup_perception.sh`, not stored in this repo): AGPL-3.0. A commercial Ultralytics licence is needed before distributing this in a closed-source product.
- `src/px4_msgs`: from [PX4/px4_msgs](https://github.com/PX4/px4_msgs) (BSD-3-Clause)
- `src/follow_sim/models/target_human` and `casual_female`: OpenRobotics "Walking person" and "Casual female" from [Gazebo Fuel](https://app.gazebosim.org/OpenRobotics)
- `src/follow_sim/models/pedestrian`: "actor" by Mingfei from [Gazebo Fuel](https://app.gazebosim.org/Mingfei/fuel/models/actor)
- `follow_gimbal` is derived from PX4's `gimbal` model (meshes loaded from PX4-Autopilot)

See each model's Fuel page for its licence.
