# Autonomous Human-Follow Drone — Design

Status: draft v1 · 2026-11-04

## Goal

On a single "Go" command an x500 (PX4 v1.17, Gazebo Harmonic, ROS 2 Jazzy) takes
off from its pad, flies the minimum-time path around/over buildings to a target
human whose GPS position is broadcast, visually confirms the right person among
several, and follows at a fixed distance. Product prototype: simulation first,
NVIDIA Jetson later.

## Requirements (agreed)

| # | Requirement |
|---|---|
| R1 | Target position is known from the human's GPS (simulated noise ±3 m, occasional jumps) |
| R2 | Buildings come from a known map; a depth camera handles unmapped obstacles |
| R3 | Path cost is **flight time**; flying over buildings is allowed |
| R4 | Target human is driven by the operator's keyboard (WASD) |
| R5 | Several people in the scene; non-targets must never be followed |
| R6 | Follow at a fixed distance (default 6 m, 5 m AGL, max 8 m/s) |
| R7 | When the target stops (> 2 s), orbit them at the follow distance, camera on target |
| R8 | Target lost for 15 s → fly to last GPS fix → expanding spiral search; RTL on low battery |
| R9 | Mission ends on an operator **Return** command (RTL + land) |
| R10 | Live Gazebo GUI + a localhost web dashboard (state, telemetry, Go / Return) |
| R11 | Compute-heavy code in C++; YOLO keeps a TensorRT path for Jetson |
| R12 | Random obstacles can be added from the dashboard; the drone must find them with its depth camera alone |
| R13 | The person's GPS position is on the dashboard from start-up, before Go |

## Architecture

```
Gazebo Harmonic
  x500_follow (gimbal RGB + depth)  <->  PX4 SITL v1.17
  target human (keyboard)                    |
  distractor people                     uXRCE-DDS
        |                                    |
        +---------------- ROS 2 -------------+

human_teleop    -> target velocity command
target_gps_sim  -> /target/gps (noisy), /target/ground_truth

occupancy map   buildings + 4 m margin, 2 m grid
depth mapper    unmapped obstacles, 30 s memory
planner         minimum-time 3D A* -> pruned legs

perception      YOLO person -> ground-ray projection
                -> multi-person tracker
                -> target selector (GPS match + re-ID)

mission_manager state machine, 20 Hz setpoints
  IDLE > TAKEOFF > TRANSIT > ACQUIRE > FOLLOW <> ORBIT
  LOST (15 s) > SEARCH (spiral) ; RETURN > LANDING
        |
control_node    offboard heartbeat + hover failsafe -> PX4
command_node    arm / offboard / land               -> PX4

dashboard       localhost web UI: state, map, GPS, camera, Go / Return, add obstacles
obstacle_spawner (sim only) random obstacles into Gazebo; never told to the planner
```

## Packages

| Package | Lang | Role | Status |
|---|---|---|---|
| `px4_msgs` | msg | Synced to PX4 v1.17 | keep, resync |
| `follow_msgs` | msg | TargetState, Track(Array), MissionState, … | new |
| `control_node` | C++ | Setpoint forwarding + vehicle commands | keep |
| `follow_perception` | Py | YOLO people, ground tracker, GPS-matched target lock | done (Phase 4) |
| `follow_sim` | Py/SDF | World, people, human teleop, GPS sim | done (Phase 1) |
| `follow_mission` (lib `follow_planning`) | C++ | Occupancy map, minimum-time planner, depth mapper | done (Phase 3) |
| `follow_mission` | C++ | Mission state machine, follow/orbit/search | done (Phase 2) |
| `follow_dashboard` | Py + web | Localhost dashboard (standard library only) | done (Phase 7) |
| `sitl_launch` | launch | One-command bring-up | adapt |

## Phases

0. ✅ **Clean-up & baseline**: remove interceptor code; sync `px4_msgs`; build; arm/takeoff/offboard from ROS.
1. ✅ **World**: city block, pad, x500_follow (34° tracking cam + depth cam), keyboard human with GPS, 5 scripted distractors.
2. ✅ **Mission manager**: state machine + heartbeat, driven by ground-truth target pose.
3. ✅ **Planning**: known map from city_map.yaml (4 m margin), minimum-time 3D A* (cost = flight time under PX4's 8/3/1.5 m/s limits) with line-of-sight pruning, carrot path following, depth-camera layer for unmapped obstacles, map-aware follow/orbit points with clear sight lines, 6 m/s cap below rooftops so the 18 m depth camera can stop in time.
4. ✅ **Perception**: YOLOv8n people → ground-ray projection → Kalman multi-person tracker → GPS-matched lock (position and 5 s displacement against the fix, GPS jumps held out, colour fingerprint vetoes re-acquisition). New ACQUIRE stage; FOLLOW/ORBIT require a camera lock.
5. ✅ **Follow/orbit control**: fixed range, yaw-to-target, velocity feed-forward, obstacle-aware standoff.
6. ✅ **Lost-target & safety**: 15 s timeout, spiral search above the rooftops, low-battery return at 30 %, pad check before landing (holds while anyone is on it), PX4 failsafe altitude set from the map (tallest building + 6 m), return home on offboard loss.
7. ✅ **Dashboard & evaluation**: live UI; scenario scripts; metrics (range error, ID switches, reacquire time, flight time vs optimum, min clearance).

## After Phase 7

- World grown to 30 buildings. The ten original blocks stayed put, so the checks in `tools/` still apply.
- Dashboard: person's GPS from start-up, add / clear random obstacles, and what the depth camera has seen (`/mission/sensed_obstacles`).
- Path following slows for corners. It used to take right angles at full speed and overshoot by over 5 m, more than the 4 m margin.
- Margin "escape" tightened: occupied cells may only be crossed to leave occupied space the drone is already in, by the nearest edge, and never re-entered. Before these two fixes, one return flight passed 1.28 m from `b_c`, and an obstacle added in flight caused a wall strike.

## Key risks

- **Wrong-person lock** when people cross paths: mitigated by GPS gating + appearance re-ID + track continuity.
- **Occlusion behind buildings**: predict from GPS + last velocity, prefer standoff points with line-of-sight.
- **Offboard drop-out**: heartbeat runs on its own timer independent of planning.
- **Jetson compute budget**: planner/mapping in C++, YOLO on TensorRT, depth grid at reduced resolution.
