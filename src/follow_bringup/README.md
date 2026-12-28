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

## On the drone, props off (the bench test)

`tools/check_bench.py` checks the whole drone on the bench, item by item, with PASS, FAIL or WARN and the likely cause. It never arms and never calls `/mission/start`. It reads topic names, the camera offset and the gimbal frame from the same params file the stack uses.

**Setup:** props off, drone disarmed, PX4 powered, RealSense and gimbal connected. Then:

```bash
ros2 launch follow_bringup hw.launch.py                # on the Jetson
python3 tools/check_bench.py --indoor                  # second terminal; drop --indoor outside with GPS
python3 tools/check_bench.py --indoor --gimbal         # then the active part, which moves the gimbal
```

**Passive checks**, which only listen:

| Area | What it checks |
|---|---|
| PX4 link | Position and attitude rates; time sync between PX4 and the Jetson (median and 95th percentile); position validity and the GPS reference; disarmed; PX4 pre-flight checks; battery; home |
| Camera | Colour and depth rates, encodings and sizes; depth aligned to colour; depth coverage (lens covered or IR emitter off shows here); camera latency against perception's `pipeline_latency_s`, with the value to set |
| Gimbal | Attitude reports and a valid quaternion |
| Stack | Nodes up, mission state, and perception's real frame rate and processing time. This is the number that shows whether the Jetson keeps up, and whether it needs TensorRT |

**`--gimbal`** moves the gimbal, and only the gimbal. It refuses if the drone is armed or a mission is running.

- **Response:** steps the pitch through 0, -20, -40 and -65°, and checks each step settles within 3°. A gimbal that hits the target instantly and exactly is flagged: it is echoing the command instead of measuring, which is open loop.
- **`gimbal_yaw_in_vehicle_frame`:** works out which frame the gimbal reports yaw in, and tells you if the params are wrong. If the drone faces within 15° of north it can't tell; turn the drone and rerun.
- **Pose chain:** finds one flat surface in the depth images and checks two things:
  - It **stays put** between pitches, within 5 cm. If not, the intrinsics, depth scale or gimbal reports are wrong.
  - It is **level or plumb**, within 3°. If not, the gimbal or IMU attitude, or the mount, is off.

  It then prints the surface's distance from the Pixhawk. Compare that with a tape measure: a difference means `camera_offset_frd` or the depth scale is wrong.

  **The pose chain needs a usable target:** a flat wall 1–3 m ahead, or the drone on a stand 0.6–1 m above a flat floor. Standing on the floor, the camera is too low: the floor is either closer than the RealSense's minimum range (about 0.3 m for the D435, 0.5 m for the D455) or seen at a grazing angle. The check then warns rather than passing.

**Then by hand:**

1. **`camera_offset_frd`:** measure from the Pixhawk to the camera's optical centre with the gimbal at about -15°, the cruise angle. The stack treats this offset as fixed. The real optical centre swings a few centimetres around the gimbal's pitch axis, which is well inside the 4 m obstacle margin.
2. **Start refusals:** `/mission/start` must refuse, with a reason, when there is no local position, no target GPS, no depth being mapped, or low battery. Only call it while one of those is true: with everything ready, it arms and takes off.
3. **Blind camera:** unplug the RealSense with the mission idle. `/mission/start` must refuse with "no depth frames being mapped". The in-flight hold ("depth camera blind ... holding") has been exercised in simulation only.

**Against PX4 SITL** (see above), with the sim params. A wall placed 1.7 m ahead gave these results:

- Every item passes except perception: about 9 Hz against 12 on this PC, because detection takes about 80 ms a frame.
- The wall stays put to 1.1 cm and is plumb to 0.5°.
- It was measured at 1.71 m.

```bash
python3 tools/check_bench.py --params $(ros2 pkg prefix follow_bringup)/share/follow_bringup/config/sim.yaml --gimbal
```

## First flights

- **Pilot:** a pilot with an RC transmitter, a kill switch, and a mode switch to Position. Switching out of Offboard aborts the mission at once; the stack never fights the pilot.
- **First flight:** start in an open field with `max_speed_mps` lowered further, the person walking.
- **Before relying on it:** check the depth noise at range, and raise `depth_max_range_m` only after that.
- **Target GPS:** `/target/gps` must come from the person's phone. Until that link exists, tethered tests can publish a `sensor_msgs/NavSatFix` by hand.
