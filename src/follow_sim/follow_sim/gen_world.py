#!/usr/bin/env python3
"""
gen_world.py — build the Gazebo world SDF from config/city_map.yaml.

  ros2 run follow_sim gen_world [--map city_map.yaml] [--out city_block.sdf]

Defaults read/write the source tree so the generated world is versioned.
World-level plugins are intentionally omitted: Gazebo then loads PX4's
server.config (physics, sensors, navsat, imu, ...).
"""
import argparse
import math
import os

import yaml

PKG_SRC = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))

BUILDING_COLORS = [
    '0.62 0.60 0.58', '0.55 0.58 0.63', '0.70 0.66 0.58',
    '0.50 0.52 0.55', '0.66 0.62 0.62',
]

TURN_TIME_S = 0.8  # actor rotate-in-place duration at each waypoint

# Static person meshes for kinematic walkers: uri, yaw that turns the mesh's
# facing direction onto model +x
WALKER_MESHES = {
    'walking_person': ('model://target_human/meshes/walking.dae', 1.5708),  # target look-alike
    'casual_female': ('model://casual_female/meshes/casual_female.dae', 0.0),
}


def building_sdf(b, i):
    c = BUILDING_COLORS[i % len(BUILDING_COLORS)]
    geom = f"<box><size>{b['sx']} {b['sy']} {b['h']}</size></box>"
    return f"""
    <model name="{b['name']}">
      <static>true</static>
      <pose>{b['x']} {b['y']} {b['h'] / 2.0} 0 0 0</pose>
      <link name="link">
        <collision name="collision"><geometry>{geom}</geometry></collision>
        <visual name="visual">
          <geometry>{geom}</geometry>
          <material><ambient>{c} 1</ambient><diffuse>{c} 1</diffuse></material>
        </visual>
      </link>
    </model>"""


def unmapped_sdf(o):
    """Cylinder that only the depth camera knows about."""
    geom = f"<cylinder><radius>{o['radius']}</radius><length>{o['h']}</length></cylinder>"
    return f"""
    <model name="{o['name']}">
      <static>true</static>
      <pose>{o['x']} {o['y']} {o['h'] / 2.0} 0 0 0</pose>
      <link name="link">
        <collision name="collision"><geometry>{geom}</geometry></collision>
        <visual name="visual">
          <geometry>{geom}</geometry>
          <material><ambient>0.75 0.35 0.1 1</ambient><diffuse>0.75 0.35 0.1 1</diffuse></material>
        </visual>
      </link>
    </model>"""


def pad_sdf(pad):
    s = pad['size']
    return f"""
    <model name="launch_pad">
      <static>true</static>
      <pose>{pad['x']} {pad['y']} 0.005 0 0 0</pose>
      <link name="link">
        <visual name="base">
          <geometry><box><size>{s} {s} 0.01</size></box></geometry>
          <material><ambient>0.15 0.15 0.15 1</ambient><diffuse>0.15 0.15 0.15 1</diffuse></material>
        </visual>
        <visual name="h_left">
          <pose>-{s * 0.2} 0 0.006 0 0 0</pose>
          <geometry><box><size>{s * 0.1} {s * 0.6} 0.001</size></box></geometry>
          <material><ambient>1 0.8 0 1</ambient><diffuse>1 0.8 0 1</diffuse></material>
        </visual>
        <visual name="h_right">
          <pose>{s * 0.2} 0 0.006 0 0 0</pose>
          <geometry><box><size>{s * 0.1} {s * 0.6} 0.001</size></box></geometry>
          <material><ambient>1 0.8 0 1</ambient><diffuse>1 0.8 0 1</diffuse></material>
        </visual>
        <visual name="h_bar">
          <pose>0 0 0.006 0 0 0</pose>
          <geometry><box><size>{s * 0.4} {s * 0.1} 0.001</size></box></geometry>
          <material><ambient>1 0.8 0 1</ambient><diffuse>1 0.8 0 1</diffuse></material>
        </visual>
      </link>
    </model>"""


def actor_sdf(p):
    """Closed-loop walking script: walk each segment, then turn in place."""
    pts = p['waypoints']
    v = p['speed']
    n = len(pts)
    yaws = []
    for i in range(n):
        (x0, y0), (x1, y1) = pts[i], pts[(i + 1) % n]
        yaws.append(math.atan2(y1 - y0, x1 - x0))

    wps = []
    t = 0.0
    for i in range(n):
        (x0, y0), (x1, y1) = pts[i], pts[(i + 1) % n]
        wps.append((t, x0, y0, yaws[i]))
        t += math.hypot(x1 - x0, y1 - y0) / v
        wps.append((t, x1, y1, yaws[i]))
        t += TURN_TIME_S
        wps.append((t, x1, y1, yaws[(i + 1) % n]))

    wp_xml = ''.join(
        f"\n          <waypoint><time>{t:.2f}</time><pose>{x} {y} 1.0 0 0 {yaw:.4f}</pose></waypoint>"
        for t, x, y, yaw in wps)
    return f"""
    <actor name="{p['name']}">
      <skin><filename>model://pedestrian/meshes/walk.dae</filename></skin>
      <animation name="walking">
        <filename>model://pedestrian/meshes/walk.dae</filename>
        <interpolate_x>true</interpolate_x>
      </animation>
      <script>
        <loop>true</loop>
        <auto_start>true</auto_start>
        <trajectory id="0" type="walking">{wp_xml}
        </trajectory>
      </script>
    </actor>"""


def walker_sdf(w):
    """Kinematic distractor: static mesh moved by VelocityControl (driven by
    pedestrian_driver), ground truth via OdometryPublisher. No collision, so
    it never blocks the target human or the drone."""
    uri, mesh_yaw = WALKER_MESHES[w['mesh']]
    (x0, y0), (x1, y1) = w['waypoints'][0], w['waypoints'][1]
    yaw = math.atan2(y1 - y0, x1 - x0)
    n = w['name']
    return f"""
    <model name="{n}">
      <pose>{x0} {y0} 0.05 0 0 {yaw:.4f}</pose>
      <link name="link">
        <gravity>false</gravity>
        <inertial>
          <pose>0 0 0.9 0 0 0</pose>
          <mass>70.0</mass>
          <inertia><ixx>20</ixx><ixy>0</ixy><ixz>0</ixz><iyy>20</iyy><iyz>0</iyz><izz>4</izz></inertia>
        </inertial>
        <visual name="visual">
          <pose>0 0 -0.02 0 0 {mesh_yaw}</pose>
          <geometry><mesh><uri>{uri}</uri></mesh></geometry>
        </visual>
      </link>
      <plugin filename="gz-sim-velocity-control-system" name="gz::sim::systems::VelocityControl">
        <topic>/model/{n}/cmd_vel</topic>
      </plugin>
      <plugin filename="gz-sim-odometry-publisher-system" name="gz::sim::systems::OdometryPublisher">
        <odom_topic>/model/{n}/odometry</odom_topic>
        <odom_frame>world</odom_frame>
        <robot_base_frame>{n}</robot_base_frame>
        <odom_publish_frequency>10</odom_publish_frequency>
        <dimensions>3</dimensions>
      </plugin>
    </model>"""


def world_sdf(m):
    o = m['origin']
    d = m['drone_spawn']
    t = m['target_spawn']
    buildings = ''.join(building_sdf(b, i) for i, b in enumerate(m['buildings']))
    buildings += ''.join(unmapped_sdf(o) for o in m.get('unmapped_obstacles', []))
    actors = ''.join(actor_sdf(p) for p in m.get('pedestrians', []))
    walkers = ''.join(walker_sdf(w) for w in m.get('walkers', []))
    return f"""<?xml version="1.0" encoding="UTF-8"?>
<!-- GENERATED by follow_sim/gen_world.py from config/city_map.yaml. Do not edit. -->
<sdf version="1.9">
  <world name="{m['world_name']}">
    <physics type="ode">
      <max_step_size>0.004</max_step_size>
      <real_time_factor>1.0</real_time_factor>
      <real_time_update_rate>250</real_time_update_rate>
    </physics>
    <gravity>0 0 -9.8</gravity>
    <magnetic_field>6e-06 2.3e-05 -4.2e-05</magnetic_field>
    <atmosphere type="adiabatic"/>
    <scene>
      <grid>false</grid>
      <ambient>0.5 0.5 0.5 1</ambient>
      <background>0.68 0.80 0.92 1</background>
      <shadows>true</shadows>
    </scene>

    <light name="sun" type="directional">
      <pose>0 0 500 0 0 0</pose>
      <cast_shadows>true</cast_shadows>
      <intensity>1</intensity>
      <direction>0.3 0.5 -0.8</direction>
      <diffuse>0.9 0.9 0.9 1</diffuse>
      <specular>0.3 0.3 0.3 1</specular>
    </light>

    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>600 600</size></plane></geometry>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>600 600</size></plane></geometry>
          <material><ambient>0.42 0.45 0.40 1</ambient><diffuse>0.42 0.45 0.40 1</diffuse></material>
        </visual>
      </link>
    </model>
{pad_sdf(m['pad'])}
{buildings}

    <include>
      <uri>model://x500_follow</uri>
      <name>x500_follow_0</name>
      <pose>{d['x']} {d['y']} {d['z']} 0 0 {d['yaw']}</pose>
    </include>

    <include>
      <uri>model://target_human</uri>
      <name>target_human</name>
      <pose>{t['x']} {t['y']} 0.05 0 0 {t['yaw']}</pose>
    </include>
{actors}
{walkers}

    <spherical_coordinates>
      <surface_model>EARTH_WGS84</surface_model>
      <world_frame_orientation>ENU</world_frame_orientation>
      <latitude_deg>{o['lat_deg']}</latitude_deg>
      <longitude_deg>{o['lon_deg']}</longitude_deg>
      <elevation>{o['alt_m']}</elevation>
    </spherical_coordinates>
  </world>
</sdf>
"""


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[1])
    ap.add_argument('--map', default=os.path.join(PKG_SRC, 'config', 'city_map.yaml'))
    ap.add_argument('--out', default=None)
    args = ap.parse_args()

    with open(args.map) as f:
        m = yaml.safe_load(f)
    out = args.out or os.path.join(PKG_SRC, 'worlds', f"{m['world_name']}.sdf")
    with open(out, 'w') as f:
        f.write(world_sdf(m))
    print(f'wrote {out}: {len(m["buildings"])} buildings, '
          f'{len(m.get("unmapped_obstacles", []))} unmapped obstacles, '
          f'{len(m.get("pedestrians", []))} pedestrians, {len(m.get("walkers", []))} walkers')


if __name__ == '__main__':
    main()
