# follow_bringup

Starts the follow stack. The stack is the same nodes and the same launch file (`core.launch.py`) in simulation and on the drone; only the parameter file and what provides the topics differ.

```text
launch/core.launch.py   the stack: control, command, perception, mission manager, dashboard
launch/hw.launch.py     the drone: uXRCE-DDS agent on the Pixhawk UART, RealSense, then core
config/sim.yaml         used by follow_sim's sim.launch.py
config/hw.yaml          the drone (values marked MEASURE must be set for your airframe)
```

**Not flown yet.** Everything below runs in simulation, and `hw.launch.py` has been run against PX4 SITL. Nothing has been checked on a real Pixhawk, Jetson or RealSense.

## What runs where

```text
Pixhawk 6C / 6X   PX4 v1.17.0, stock firmware. Owns stabilisation, position control and
                  every failsafe. Closed loop at every level; flies without the Jetson.
Jetson            hw.launch.py. Sends position + velocity setpoints at 20 Hz in Offboard
                  mode and aims the gimbal. If it stops, PX4 holds or returns home.
RealSense         on the gimbal, USB 3 to the Jetson: colour for perception, depth
                  aligned to it for obstacles.
```

The stack talks to the world only through topics. These are what `hw.launch.py` provides on the drone and Gazebo provides in simulation:

```text
/fmu/out/*, /fmu/in/*        PX4 over uXRCE-DDS
colour image + camera_info   perception (image_topic, camera_info_topic)
depth image + camera_info    mission manager (depth_topic, depth_info_topic), aligned to colour
/target/gps                  the person's phone (NavSatFix). The phone link is not built yet
```

Flash stock PX4 **v1.17.0**. `px4_msgs` in this workspace matches v1.17.0, and its stock uXRCE-DDS topic list has everything the stack uses, so no custom firmware is needed. A different PX4 version needs matching `px4_msgs`.

## Wiring

- **Pixhawk TELEM2 to the Jetson's UART.** Connect TX to RX, RX to TX, and GND. Both sides are 3.3 V. On an Orin with JetPack 6 the 40-pin header UART (pins 8 and 10) is usually `/dev/ttyTHS1`; check with `ls /dev/ttyTHS*`. Nothing else may use that port, including a serial console.
- **RealSense to a Jetson USB 3 port.** On USB 2 it falls back to lower modes and may not provide 1280×720.
- **Gimbal: prefer one that speaks MAVLink Gimbal Protocol v2**, on another TELEM port. It reports its real attitude, which the stack needs to place every depth pixel and every detected person. With a PWM gimbal, PX4 can only report the angle it commanded (open loop). Any lag or error then appears directly as obstacles and people in the wrong place.

## PX4 parameters

Set these once in QGroundControl:

```text
uXRCE-DDS link to the Jetson
  UXRCE_DDS_CFG     TELEM2
  SER_TEL2_BAUD     921600          must match hw.launch.py fcu_baud
  UXRCE_DDS_SYNCT   1               PX4 time synced to the Jetson (the default; the stack relies on it)
  MAV_1_CONFIG      not TELEM2      on some boards MAVLink uses TELEM2 by default

Gimbal (MAVLink Gimbal Protocol v2)
  MNT_MODE_IN       MAVLink gimbal protocol v2     the stack aims it with gimbal-manager commands
  MNT_MODE_OUT      MAVLink gimbal protocol v2
  MAV_2_CONFIG      the gimbal's TELEM port, with its baud rate

If the Jetson stops sending setpoints
  COM_OF_LOSS_T     1.0 s
  COM_OBL_RC_ACT    Return           (or Hold, if a pilot is always ready)
  RTL_RETURN_ALT    above everything at the site
```

**Simulator-only settings: do not copy them to the Pixhawk.**

- `NAV_DLL_ACT 0` turns off the ground-station-loss failsafe.
- The sim zeroes the `CAL_MAG*` offsets every start; a real magnetometer must be calibrated.
- Keep a radio link and an RC transmitter.

## Jetson setup

1. **Software:** JetPack 6 (Ubuntu 22.04) and ROS 2 Humble. Build this workspace. The simulator packages build too, and are not started.
2. **uXRCE-DDS agent, the same version as on the PC:**

   ```bash
   git clone -b v2.4.3 https://github.com/eProsima/Micro-XRCE-DDS-Agent.git
   cd Micro-XRCE-DDS-Agent && mkdir build && cd build && cmake .. && make && sudo make install && sudo ldconfig
   ```

3. **RealSense:** `sudo apt install ros-humble-realsense2-camera`.
4. **Serial port access:** `sudo usermod -aG dialout $USER`, then log in again.
5. **Perception:** `tools/setup_perception.sh` is for x86 PCs; pip's PyTorch on the Jetson runs on the CPU only. Install NVIDIA's PyTorch build for JetPack 6 into a venv instead, then `pip install ultralytics`. A TensorRT detector is the planned next step.
6. **Clock:** let the clock settle (NTP) before flying. A jump in the Jetson clock forces PX4 to re-synchronise, and the stack holds position while frames can't be matched to poses.

## Run

```bash
ros2 launch follow_bringup hw.launch.py
# options: fcu_device:=/dev/ttyTHS1 fcu_baud:=921600 camera:=realsense perception:=true
#          city_map:=<surveyed buildings, follow_sim city_map.yaml format>   (default: none)
```

The dashboard has no login and listens on the Jetson's localhost only. Reach it from a laptop with `ssh -L 8080:localhost:8080 <jetson>`, then open http://localhost:8080.

The launch stops with a clear message if the UART is missing or not accessible, if MicroXRCEAgent is not installed, or if realsense2_camera is not installed.

### Without a map

Without `city_map`, obstacles come only from the depth camera:

- **Speed:** limited everywhere to what the depth range can stop for. With `depth_max_range_m: 8` that is about 3.4 m/s.
- **Area:** the drone flies only within `map_border_m` (200 m) of where PX4 started.
- **Clearance:** in simulation without a map, the closest pass to a building was 1.8 m, against 3.1 m or more with one.

### Home

Home is PX4's home position. PX4 publishes it only when it changes. If the stack starts after that, it uses the take-off point, which is where PX4 resets home on arming anyway.

## Bench test against PX4 SITL

This checks the hardware launch path on the PC, with no props and nothing flying:

```bash
ros2 launch follow_sim sim.launch.py core:=false
ros2 launch follow_bringup hw.launch.py fcu:=none camera:=none \
    params_file:=$(ros2 pkg prefix follow_bringup)/share/follow_bringup/config/sim.yaml
```

`tools/check_obstacles.py` passes this way: depth camera only, no map, home missed and taken from the take-off point.

## On the drone, props off

1. **Links:** check that data arrives from PX4, the RealSense and the gimbal:
   - `ros2 topic hz /fmu/out/vehicle_local_position_v1`
   - `/follow/rs/color/image_raw` and `/follow/rs/aligned_depth_to_color/image_raw`
   - `/fmu/out/gimbal_device_attitude_status`

   Each subscriber also warns, with the reason, when it drops frames.
2. **`camera_offset_frd`:** measure from the Pixhawk to the camera's optical centre, with the gimbal level.
3. **`gimbal_yaw_in_vehicle_frame`:** lock the gimbal yaw and turn the drone by hand. If the quaternion in `gimbal_device_attitude_status` keeps its yaw, the gimbal reports in the earth frame (`false`); if its yaw follows the drone, set `true`.
4. **Pose chain:** run `depth_cloud` and RViz (commands in `hw.yaml`). Point the camera at a wall, then turn and tilt the drone and the gimbal. The wall in the cloud must stay still. If it swings, the offset or the gimbal frame is wrong.
5. **Start checks:** `/mission/start` must refuse with a reason when there is:
   - no local position
   - no target GPS
   - no depth being mapped
   - low battery
6. **Blind camera:** unplug the RealSense with the mission idle. `/mission/start` must refuse with "no depth frames being mapped". The in-flight hold ("depth camera blind ... holding") has been exercised in simulation only.

## First flights

- **Pilot:** a pilot with an RC transmitter, a kill switch, and a mode switch to Position. Switching out of Offboard aborts the mission at once; the stack never fights the pilot.
- **First flight:** start in an open field with `max_speed_mps` lowered further, the person walking.
- **Before relying on it:** check the depth noise at range, and raise `depth_max_range_m` only after that.
- **Target GPS:** `/target/gps` must come from the person's phone. Until that link exists, tethered tests can publish a `sensor_msgs/NavSatFix` by hand.
