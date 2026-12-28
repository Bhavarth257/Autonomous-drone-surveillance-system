# Autonomous Search-and-Rescue Drone

A person who needs help shares their GPS location by choice. On one command, the drone takes off, flies to them around buildings, confirms the right person with its camera, and stays with them until it is told to come home.

It is tested in simulation. The same stack, with the same launch file and nodes, starts on an NVIDIA Jetson with a Pixhawk and a RealSense through [`follow_bringup`](src/follow_bringup/README.md). It has not flown on hardware yet.

**Stack:** PX4 v1.17 · Gazebo Harmonic · ROS 2 Jazzy (or Humble on Ubuntu 22.04) · x500 with a 3-axis gimbal RGB-D camera, which both tracks the person and sees obstacles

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
- or Ubuntu 22.04, ROS 2 Humble, Gazebo Harmonic, and a Harmonic build of `ros_gz`: `ros-humble-ros-gzharmonic`, or `ros_gz` (humble branch) built from source with `GZ_VERSION=harmonic` if you need to keep the Fortress `ros-humble-ros-gz`. The Fortress bridge cannot reach the Harmonic simulator, and the launch refuses to start with it
- PX4-Autopilot v1.17 at `~/PX4-Autopilot`, built with `make px4_sitl`
- `MicroXRCEAgent` on the `PATH`
- Perception environment (PyTorch and YOLO, about 6 GB): `tools/setup_perception.sh`
- Optional, for voice commands: `pip3 install --user vosk` and the small English model (68 MB) unzipped to `~/.local/share/vosk/vosk-model-small-en-us-0.15` (from https://alphacephei.com/vosk/models). Without it the dashboard works as before, and the Voice chip says the model is missing

### Build and run

```bash
cd ~/Autonomous_Stack
colcon build --symlink-install
source install/setup.bash
ros2 launch follow_sim sim.launch.py
```

This starts Gazebo, PX4, the follow stack (perception, the mission manager, the dashboard, from `follow_bringup`'s `core.launch.py`), and windows for the keyboard, the camera and the depth view (a depth image and a 3D point cloud, in RViz).

Options go on the end of the launch command, written as `name:=value`. These are the defaults:

```text
Windows
  gui:=true                  Gazebo window
  teleop:=true               terminal for driving the person
  camera:=true               live camera view
  rviz:=true                 live depth image and 3D point cloud in RViz
  qgc:=false                 QGroundControl

System
  perception:=true           false flies on simulator ground truth, to test planning alone
  mission:=true              mission manager
  dashboard:=true            web dashboard
  dashboard_port:=8080       dashboard port
  core:=true                 false: simulator only, to run the stack separately (follow_bringup hw.launch.py)

Paths
  px4_dir:=~/PX4-Autopilot   where PX4 is installed
```

Common combinations:

```bash
# Before running the check scripts: no keyboard window
ros2 launch follow_sim sim.launch.py teleop:=false

# Test planning only, without the camera or YOLO
ros2 launch follow_sim sim.launch.py teleop:=false perception:=false

# No windows at all
ros2 launch follow_sim sim.launch.py gui:=false teleop:=false camera:=false rviz:=false
```

### Fly a mission

Open **http://localhost:8080**. If **Go** answers "no target position", perception is still loading, so try again in a few seconds.

```text
Go                take off and go to the person
Hold / Resume     stop where it is (the camera keeps watching the person) / carry on
Return home       fly back, check the pad is clear, and land
Land here         land straight down where it is now (click twice to confirm)
Follow            click a person in the camera, on the map or in the list to follow them
                  instead of the GPS match; "Back to GPS choice" hands back
Follow settings   follow distance (3-25 m) and height (3-40 m), also in flight
Add obstacle      drop one random obstacle into the simulation, without telling the drone
Add 5             the same, five at once (the obstacle buttons appear only in simulation)
Clear obstacles   remove them; the drone forgets what it saw within 30 s
Follow view       zoom the map onto the drone
Save map          download the satellite map around the drone, or around a pasted
                  "lat, lon" (500 m, 1 km or 2 km), for use without internet
```

The map is satellite imagery (Esri World Imagery, no key needed) under the drone, home, the person's GPS, the people the camera sees, the planned route and what the depth camera has found. Tiles come through the dashboard, which keeps every tile it has shown in `~/.cache/follow_dashboard/tiles`, so an area seen once also shows without internet. Before a field test, paste the site's coordinates (Google Maps copies them as `18.5204, 73.8567`) and press **Save map for offline** while you still have internet: 1 km around a point is at most about 650 tiles and 15 MB (fewer nearer the equator). Fetching tiles tells Esri which area you are looking at.

Under the buttons, a health strip shows each link at a glance: PX4 (rate, flight mode, armed, failsafe), the mission controller, camera and detector rates, the depth camera, the person's GPS and the camera lock. The event log records state changes, operator commands, lock changes, links lost and restored, and warnings from the stack's nodes.

Add obstacles after Go to put them on the drone's route. Before Go there is no route yet, so they land almost at random.

The dashboard binds to localhost only and has no login.

### Voice commands

Hold **Hold to talk** (or the V key), speak, and let go. Speech is recognised on the laptop by Vosk, offline, against a fixed list of command words, so random speech is ignored rather than guessed at. The first press asks for microphone access, which browsers allow only on `http://localhost`. The box next to the button takes the same commands typed.

```text
take off [to 10 metres]     take off and hover (default height: takeoff_alt_m)  needs "confirm"
land                        land where it is                                    needs "confirm"
start [the mission]         take off and go to the person                       needs "confirm"
go to 20 metres             fly to that height
climb 5 / go down 5         up or down by that much
turn right 90 / turn around turn on the spot (left, right, around)
move forward 10             fly 10 m forward, back, left or right of the current heading
hold / resume               stop where it is / carry on
follow                      hand back to the mission: go after the person
return / go home            fly home and land
confirm / cancel            answer a command that needs confirming (within 10 s)
```

Any movement command (height, climb, turn, move) stops the mission and puts the drone in `MANUAL`: it hovers and does only what it is told until **follow**. Moves go through the planner and the depth camera like any other flight, and a height change into an obstacle, below 2 m or above 50 m is refused (`manual_min_alt_m`, `manual_max_alt_m`; one move is at most `manual_max_move_m`, 50 m). Low battery still sends it home.

Without the dashboard:

```bash
ros2 service call /mission/start std_srvs/srv/Trigger
ros2 service call /mission/return std_srvs/srv/Trigger
ros2 service call /mission/hold std_srvs/srv/SetBool "{data: true}"     # false resumes
ros2 service call /mission/land std_srvs/srv/Trigger
ros2 service call /mission/manual follow_msgs/srv/ManualCommand "{command: 4, value: 90.0}"   # turn right 90; see the .srv
ros2 service call /perception/select_target follow_msgs/srv/SelectTarget "{track_id: 3}"   # -1: back to GPS
ros2 param set /mission_manager follow_distance_m 8.0
ros2 topic echo /mission/state --field state_name
```

Drive the person in the teleop window:

```text
w / s       walk faster / slower
a / d       turn while held
q / e       side-step while held
space / x   stop
```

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

Blue is simulation, orange is mission and flight control, green is perception, and purple is the dashboard. PX4 has no ROS node of its own: its topics arrive through MicroXRCEAgent. Topics with nobody on the other end are hidden, as are the camera and depth viewers and control inputs this mission does not use.

To see it live, with the simulation running:

```bash
source install/setup.bash
rqt_graph
```

Choose **Nodes/Topics (all)** in the drop-down. Untick **Dead sinks** and **Leaf topics** to include topics with nobody on the other end, such as those going to PX4. Expect far more clutter than the image above.

### Nodes

```text
follow_mission (C++)
  mission_manager       state machine, path planning, depth map, gimbal aim, 20 Hz setpoints

follow_perception (Python)
  perception_node       finds people and decides which one is the target

control_node (C++)
  flight_control_node   forwards setpoints to PX4, keeps the offboard heartbeat alive
  command_node          arm, offboard mode, land

follow_dashboard (Python)
  dashboard_node        web page, using the standard library only

follow_sim (Python)
  target_gps_sim        simulated phone GPS with realistic error
  obstacle_spawner      adds and removes random obstacles (simulation only)
  human_teleop          keyboard control of the person
  pedestrian_driver     walks the distractor people
  depth_cloud           3D point cloud of the depth camera, for RViz only

ros_gz_bridge (C++)
  gz_bridge             Gazebo to ROS topics: cameras and the person
  gz_walker_bridge      Gazebo to ROS topics: the distractor people
```

### Main topics and services

```text
Finding the person
  /target/gps                     NavSatFix, 1 Hz: the person's shared location
  /target/estimate                TargetState, 20 Hz: GPS until the camera locks on, then the camera
  /perception/tracks              TrackArray: everyone the camera can see

Mission and control
  /mission/state                  MissionState, 10 Hz: current stage, target and setpoint
  /mission/path                   Path: current planned route
  /mission/sensed_obstacles       PoseArray, 2 Hz: what the depth camera has added to the map
  /control/trajectory             TrajectorySetpoint, 20 Hz: position, velocity and yaw

Cameras
  /follow/tracking_cam/image        Image, 1280x720, 15 Hz: gimbal camera, colour
  /follow/tracking_cam/depth_image  Image, 1280x720, 15 Hz: depth aligned to the colour image
  /follow/tracking_cam/camera_info  CameraInfo: intrinsics of both
  (on the drone: /follow/rs/color/... and /follow/rs/aligned_depth_to_color/..., set in the params file)

Simulation only
  /sim/obstacles                  String: added obstacles as JSON, for display and checks only

Services
  /mission/start                  start a mission (Trigger)
  /mission/return                 come home and land (Trigger)
  /mission/hold                   stop where it is / resume (SetBool)
  /mission/land                   land where it is (Trigger)
  /mission/manual                 operator commands: take off, height, climb, turn, move, follow (ManualCommand)
  /perception/select_target       follow a chosen track, or -1 for the GPS match (SelectTarget)
  /sim/obstacles/add              add one random obstacle (Trigger)
  /sim/obstacles/clear            remove all of them (Trigger)
```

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
    IDLE --> TAKEOFF: take off (voice)
    TAKEOFF --> MANUAL: at height, from voice
    MANUAL --> TRANSIT: follow
```

A voice movement command moves any following stage to `MANUAL` (not drawn). Return home, or a battery at 30 %, moves any flying stage to `RETURN`. If PX4 leaves offboard mode, the mission goes straight to `IDLE` and does not fight the autopilot.

`TRANSIT` only needs GPS. `FOLLOW` and `ORBIT` need the camera, so the drone never settles on someone it has not confirmed.

## How each part works

### Path planning

- **Map:** buildings come from `city_map.yaml` on a 3D grid with 2 m cells. Each is padded by 4 m at the sides and 3 m above the roof. The drone flies between 3 m and 60 m.
- **Route:** A\* minimises flight time, so climbing over a low building competes fairly with going around a tall one. The result is shortened to straight line-of-sight legs.
- **Following the route:** a point 4 m ahead on the path pulls the drone along. It slows for each corner, because taking a right angle at full speed overshoots by more than the safety margin.
- **Speed:** below the rooftops, no faster than the depth camera can stop it for: 4.4 m/s with its 10 m range, allowing 0.5 s to react, braking at 2.5 m/s² and the 4 m margin. Above them, 8 m/s. Without a map nothing is known to be clear, so the lower limit applies at every height.
- **Replanning:** every 5 s, whenever the path ahead is blocked, or when the goal moves. If the block is within braking distance, it holds position until a new path arrives.
- **Inside a safety zone:** if a margin or a new detection ends up around the drone, it leaves by the nearest edge and cannot go back in.

### Depth-camera obstacle avoidance

There is one camera, on the gimbal, giving colour and depth aligned to it, as a RealSense does. Each depth frame is placed where the camera was when it was taken: PX4's position and attitude and the gimbal's attitude, interpolated to the frame's timestamp. It is then projected into the map (`depth_mapper`). Anything that is not a known building and is above 2.2 m, clear of people's heads, is marked occupied with a 4 m margin. Marks last 30 s and are refreshed while the obstacle stays in view.

The depth camera sees 10 m. In transit and on the way home, the drone turns to face its direction of travel and the gimbal looks ahead and 15° down. Below the rooftops, if no depth frame has been mapped for 1 s (camera stopped, or frames that cannot be placed), the drone holds position. Start is refused until depth is flowing.

In RViz, the depth image is near-dark and far-bright, and the point cloud is coloured by height. The cloud comes from `depth_cloud`, a display-only node: the mission manager never reads it.

### Finding the right person

1. YOLOv8n detects people at 12 Hz.
2. Each detection is projected to a ground position using the camera pose.
3. A Kalman multi-person tracker follows them over time.
4. Each GPS fix scores every track on two things: how close it is, and how similarly it has moved over the last 5 s. GPS drift cancels out in the movement test, so someone walking elsewhere cannot match, however close they stand or however alike they look.
5. A lock needs one clear winner and is never guessed. Sudden GPS jumps are held out, and a colour fingerprint can veto a candidate when re-acquiring.

### Safety behaviours

```text
Mission manager stalls for 500 ms   flight_control_node holds a hover
Offboard link lost                  PX4 flies home by itself at the tallest building + 6 m
Battery at 30 %                     returns home, and refuses to start at or below that
Depth camera blind for 1 s          holds position below the rooftops; start is refused
Someone on the pad                  stops 8 m short, looks, holds until clear for 2 s
No clear standoff point             picks another bearing with a clear camera view of the person
```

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
│   │   │   ├── x500_follow/   drone: x500 + gimbal
│   │   │   ├── follow_gimbal/ 3-axis gimbal, RGB-D camera
│   │   │   ├── target_human/  person you drive
│   │   │   ├── pedestrian/    scripted walkers
│   │   │   └── casual_female/ distractor person
│   │   ├── worlds/            city_block.sdf (generated)
│   │   └── test/
│   ├── follow_bringup/        the stack's launch: core (sim and drone), hw (Jetson), params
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
python3 -m pytest tools/test
```

Bench test of the drone, props off: `tools/check_bench.py`, described in [`follow_bringup`](src/follow_bringup/README.md#on-the-drone-props-off-the-bench-test). It also runs against PX4 SITL.

Live checks need the simulation running. **Close `human_teleop` first**, or launch with `teleop:=false`.

```text
Launch with the defaults
  tools/check_phase1.py        hover, camera, driving the person, GPS error
  tools/check_phase4.py        right person, look-alike
  tools/check_phase5.py        running, zigzag, stop-go
  tools/check_phase6.py        search, occupied pad, battery
  tools/check_obstacles.py     random obstacles added in flight
  tools/check_failsafe.py      kills nodes in flight; restart afterwards

Launch with perception:=false
  tools/check_phase2.py        follow, orbit, lost, return
  tools/check_phase3.py        walls, corners, the tower

Launch with teleop:=false
  tools/evaluate.py --runs 3   scored evaluation; rewrites docs/evaluation/results.md
```

Latest scored evaluation, from 3 complete missions judged on simulator ground truth ([full results](docs/evaluation/results.md)):

```text
Wrong person followed                      0 %
Closest pass to any obstacle               3.34 m (target: at least 1.5 m)
Flight time vs planned optimum             1.14x
Follow distance error, mean per scenario   0.39 to 0.86 m
Take-off complete to camera lock           31.6 s
Re-finding a person who reappears          7.0 s
Landing error from pad centre              0.10 m
```

## Known limits

- **Simulated data only.** People, camera, GPS and battery are all simulated, and real footage will behave differently.
- **Not flown on hardware.** `hw.launch.py` and its parameters exist, but camera offset and gimbal yaw frame still have to be measured on the airframe, and YOLO runs in PyTorch (TensorRT not built). See [`follow_bringup`](src/follow_bringup/README.md).
- **Scored evaluation predates the gimbal RGB-D camera.** The figures above were measured with the earlier fixed forward depth camera; `tools/check_obstacles.py` and `tools/check_phase3.py` pass with the new one, but `tools/evaluate.py` has not been rerun.
- **Camera lock is not yet reliable after some moves.** One run kept the lock for only 6.4 % of a walk round a corner, and one re-lock timed out at 70 s. Neither is explained yet.
- **Depth only where the gimbal looks.** One camera tracks the person and sees obstacles. While following or circling it faces the person, so an obstacle off to the side may go unseen.
- **Dashboard has no login.** It is safe only while bound to localhost.

Design and requirements are in [`docs/design/human_follow_design.md`](docs/design/human_follow_design.md).

## Third-party assets

- **Ultralytics YOLO** (person detection, installed by `tools/setup_perception.sh`, not stored in this repo): AGPL-3.0. A commercial Ultralytics licence is needed before distributing this in a closed-source product.
- `src/px4_msgs`: from [PX4/px4_msgs](https://github.com/PX4/px4_msgs) (BSD-3-Clause)
- `src/follow_sim/models/target_human` and `casual_female`: OpenRobotics "Walking person" and "Casual female" from [Gazebo Fuel](https://app.gazebosim.org/OpenRobotics)
- `src/follow_sim/models/pedestrian`: "actor" by Mingfei from [Gazebo Fuel](https://app.gazebosim.org/Mingfei/fuel/models/actor)
- `follow_gimbal` is derived from PX4's `gimbal` model (meshes loaded from PX4-Autopilot)

See each model's Fuel page for its licence.
