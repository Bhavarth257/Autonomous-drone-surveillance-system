# follow_sim

City-block Gazebo scenario for the human-follow drone (PX4 v1.17, Gazebo Harmonic, ROS 2 Jazzy).

## Run

```bash
cd ~/Autonomous_Stack
colcon build --symlink-install
source install/setup.bash
# optional args: gui:=true teleop:=true camera:=true rviz:=true
#                perception:=true qgc:=false mission:=true
ros2 launch follow_sim sim.launch.py
```

`teleop:=true` opens a terminal for driving the target human:

| Key | Action |
|---|---|
| `w` / `s` | faster / slower walk (sticky, -1..3 m/s) |
| `a` / `d` | turn while held |
| `q` / `e` | side-step while held |
| `space` / `x` | stop |

Run it by hand with `ros2 run follow_sim human_teleop`.

## What's in the world

- **Map**: [config/city_map.yaml](config/city_map.yaml) is the single source of truth for buildings (30 of them on a 44 m grid, 6–40 m tall), the pad, spawns and pedestrian routes. Regenerate the world after editing: `ros2 run follow_sim gen_world`.
- **Drone** `x500_follow_0` on the pad at the origin. PX4 runs standalone and attaches to it.
  - `tracking_cam`: on the gimbal, RGB-D like a RealSense with depth aligned to colour: 1280×720, 15 Hz, fx = fy = 931.2 px, depth 0.28–12 m (32FC1 metres, +inf beyond).
- **Target human** (`target_human`): driven by Gazebo VelocityControl from the keyboard. Buildings block it.
- **Unmapped tower**: an obstacle that exists in the world but is not in the planner's map, so only the depth camera can find it (`unmapped_obstacles` in `city_map.yaml`).
- **Random obstacles**: added while running, from the dashboard or `ros2 service call /sim/obstacles/add std_srvs/srv/Trigger`. Like the tower, they are unknown to the planner. They vanish when the simulation restarts.
- **Pedestrians**: 5 scripted, animated actors that the drone must never follow. They don't appear in Gazebo pose topics.

## Topics

| Topic | Type | Notes |
|---|---|---|
| `/target/gps` | `sensor_msgs/NavSatFix` | 1 Hz phone-grade fix: ~3 m RMS drifting bias, 6–12 m jumps every ~120 s |
| `/target/ground_truth` | `follow_msgs/TargetState` | NED relative to the pad (= PX4 local origin), 20 Hz. Testing only |
| `/target_human/cmd_vel` | `geometry_msgs/Twist` | body frame |
| `/target_human/odom` | `nav_msgs/Odometry` | Gazebo ENU world |
| `/follow/tracking_cam/{image,depth_image,camera_info}` | `sensor_msgs` | one camera_info for both images |
| `/sim/obstacles` | `std_msgs/String` | latched JSON list of the added obstacles (truth, for display and checks only) |

Services: `/sim/obstacles/add` and `/sim/obstacles/clear` (`std_srvs/Trigger`).

## Checks

```bash
# unit tests: geodesy, GPS noise statistics, teleop keys
python3 -m pytest src/follow_sim/test

# live: hover, camera frame, human drive, GPS error
python3 tools/check_phase1.py

# live: offboard takeoff / hold / land
python3 tools/smoke_test_offboard.py
```

## Notes

- `NAV_DLL_ACT` is set to 0 at launch. The ROS 2 stack acts as the ground station, so no MAVLink GCS is needed to arm.
- GUI processes are started without the VS Code snap's `GTK_PATH`/`LOCPATH` variables. Those variables crash `gz sim -g`.
- Sensor links carry realistic mass and inertia (60 g). Near-massless links on fixed joints made the ODE physics engine diverge and flip the vehicle.
