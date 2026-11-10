#!/usr/bin/env python3
"""
obstacle_spawner.py — random obstacles for testing depth-camera avoidance.

Simulation only. Obstacles are added to the running Gazebo world and are NOT
told to the drone: the mission manager still only loads the buildings from
city_map.yaml, so it has to find these with its depth camera.

Services:
  /sim/obstacles/add    std_srvs/Trigger   add one random obstacle
  /sim/obstacles/clear  std_srvs/Trigger   remove all of them

Publications:
  /sim/obstacles        std_msgs/String    latched JSON list, NED relative to the
                                           pad: {name, n, e, radius, h, shape}

Most obstacles go on the part of the drone's planned path still ahead of it,
so that adding one in flight actually tests something. Before the first plan
there is only the straight line to the person, which mostly crosses buildings,
so obstacles added before Go land nearly at random. None appear on the pad, or
close to the person or the drone: the depth camera needs room to see them coming.
"""
import json
import math
import random
import subprocess

import rclpy
import yaml
from nav_msgs.msg import Odometry, Path
from px4_msgs.msg import VehicleLocalPosition
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from std_msgs.msg import String
from std_srvs.srv import Trigger

MAX_OBSTACLES = 40
ROUTE_SHARE = 0.6        # fraction placed on the route
ROUTE_SPREAD_M = 6.0     # sideways scatter around the route
CITY_BORDER_M = 15.0     # open ground used around the buildings
PAD_CLEAR_M = 15.0
PERSON_CLEAR_M = 12.0
DRONE_CLEAR_M = 20.0     # beyond the depth camera's 18 m range
BUILDING_GAP_M = 1.5
OBSTACLE_GAP_M = 8.0
MIN_RADIUS, MAX_RADIUS = 0.6, 2.0
MIN_HEIGHT, MAX_HEIGHT = 8.0, 25.0
GZ_TIMEOUT_MS = 3000


def _spot_is_clear(x, y, radius, city, drone, person, others):
    for b in city['buildings']:
        dx = max(b['x'] - b['sx'] / 2 - x, 0, x - b['x'] - b['sx'] / 2)
        dy = max(b['y'] - b['sy'] / 2 - y, 0, y - b['y'] - b['sy'] / 2)
        if math.hypot(dx, dy) < radius + BUILDING_GAP_M:
            return False
    if math.hypot(x - city['pad']['x'], y - city['pad']['y']) < PAD_CLEAR_M + radius:
        return False
    if person is not None and math.dist((x, y), person) < PERSON_CLEAR_M + radius:
        return False
    if drone is not None and math.dist((x, y), drone) < DRONE_CLEAR_M + radius:
        return False
    return all(math.dist((x, y), (o['x'], o['y'])) >= OBSTACLE_GAP_M + radius + o['radius'] for o in others)


def _point_on_route(rng, route):
    """Random point on a polyline, weighted by length, with sideways scatter."""
    legs = [(a, b, math.dist(a, b)) for a, b in zip(route, route[1:])]
    total = sum(length for _, _, length in legs)
    if total < 1e-6:
        return None
    s = rng.uniform(0.0, total)
    for a, b, length in legs:
        if s <= length:
            t = s / length
            return (a[0] + (b[0] - a[0]) * t + rng.uniform(-ROUTE_SPREAD_M, ROUTE_SPREAD_M),
                    a[1] + (b[1] - a[1]) * t + rng.uniform(-ROUTE_SPREAD_M, ROUTE_SPREAD_M))
        s -= length
    return None


def route_ahead(route, drone):
    """The part of a polyline from the point nearest the drone onward."""
    if drone is None or len(route) < 2:
        return route
    best, start, at = math.inf, 0, route[0]
    for i, (a, b) in enumerate(zip(route, route[1:])):
        dx, dy = b[0] - a[0], b[1] - a[1]
        length2 = dx * dx + dy * dy
        t = 0.0 if length2 < 1e-9 else max(0.0, min(1.0, ((drone[0] - a[0]) * dx + (drone[1] - a[1]) * dy) / length2))
        p = (a[0] + dx * t, a[1] + dy * t)
        d = math.dist(p, drone)
        if d < best:
            best, start, at = d, i, p
    return [at] + route[start + 1:]


def find_spot(rng, city, radius, drone=None, person=None, others=(), route=None, tries=400):
    """A free (x, y) in Gazebo ENU, or None if nothing suitable was found."""
    xs = [v for b in city['buildings'] for v in (b['x'] - b['sx'] / 2, b['x'] + b['sx'] / 2)]
    ys = [v for b in city['buildings'] for v in (b['y'] - b['sy'] / 2, b['y'] + b['sy'] / 2)]
    x0, x1 = min(xs) - CITY_BORDER_M, max(xs) + CITY_BORDER_M
    y0, y1 = min(ys) - CITY_BORDER_M, max(ys) + CITY_BORDER_M
    on_route = bool(route) and rng.random() < ROUTE_SHARE  # decided once, or open ground wins every retry
    for _ in range(tries):
        p = _point_on_route(rng, route) if on_route else None
        x, y = p if p else (rng.uniform(x0, x1), rng.uniform(y0, y1))
        if x0 <= x <= x1 and y0 <= y <= y1 and _spot_is_clear(x, y, radius, city, drone, person, others):
            return x, y
    return find_spot(rng, city, radius, drone, person, others, None, tries) if on_route else None


def obstacle_sdf(name, x, y, radius, h, shape):
    """One-line SDF, single-quoted so it can sit inside a gz text-proto string."""
    if shape == 'box':
        side = radius * math.sqrt(2.0)  # same corner distance as the radius
        geom = f'<box><size>{side:.2f} {side:.2f} {h:.2f}</size></box>'
    else:
        geom = f'<cylinder><radius>{radius:.2f}</radius><length>{h:.2f}</length></cylinder>'
    color = '0.85 0.2 0.75 1'
    return (f"<sdf version='1.9'><model name='{name}'><static>true</static>"
            f"<pose>{x:.2f} {y:.2f} {h / 2.0:.2f} 0 0 0</pose><link name='link'>"
            f"<collision name='collision'><geometry>{geom}</geometry></collision>"
            f"<visual name='visual'><geometry>{geom}</geometry>"
            f"<material><ambient>{color}</ambient><diffuse>{color}</diffuse></material></visual>"
            f"</link></model></sdf>")


class ObstacleSpawner(Node):
    def __init__(self):
        super().__init__('obstacle_spawner')
        with open(self.declare_parameter('city_map', '').value) as f:
            self.city = yaml.safe_load(f)
        self.world = self.city['world_name']
        seed = self.declare_parameter('seed', 0).value
        self.rng = random.Random(seed if seed else None)
        self.pad = (self.city['pad']['x'], self.city['pad']['y'])
        self.obstacles = []   # ENU, as placed
        self.next_id = 0
        self.drone = self.person = None
        self.route = []       # planned path, ENU

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.list_pub = self.create_publisher(String, '/sim/obstacles', latched)
        self.create_subscription(VehicleLocalPosition, '/fmu/out/vehicle_local_position_v1',
                                 self.on_drone, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/target_human/odom', self.on_person, 10)
        self.create_subscription(Path, '/mission/path', self.on_path, latched)
        self.create_service(Trigger, '/sim/obstacles/add', self.on_add)
        self.create_service(Trigger, '/sim/obstacles/clear', self.on_clear)
        self.publish_list()

    def on_drone(self, m):
        self.drone = (float(m.y) + self.pad[0], float(m.x) + self.pad[1])

    def on_person(self, m):
        self.person = (m.pose.pose.position.x, m.pose.pose.position.y)

    def on_path(self, m):
        self.route = [(p.pose.position.y + self.pad[0], p.pose.position.x + self.pad[1]) for p in m.poses]

    def publish_list(self):
        px, py = self.pad
        listing = [{'name': o['name'], 'n': o['y'] - py, 'e': o['x'] - px, 'radius': o['radius'],
                    'h': o['h'], 'shape': o['shape']} for o in self.obstacles]
        self.list_pub.publish(String(data=json.dumps(listing)))

    def gz_service(self, service, reqtype, req):
        result = subprocess.run(
            ['gz', 'service', '-s', f'/world/{self.world}/{service}', '--reqtype', reqtype,
             '--reptype', 'gz.msgs.Boolean', '--timeout', str(GZ_TIMEOUT_MS), '--req', req],
            capture_output=True, text=True, timeout=GZ_TIMEOUT_MS / 1000 + 2)
        return result.returncode == 0 and 'true' in result.stdout

    def current_route(self):
        if len(self.route) >= 2:
            return route_ahead(self.route, self.drone)
        return [self.drone, self.person] if self.drone and self.person else None

    def on_add(self, _request, response):
        if len(self.obstacles) >= MAX_OBSTACLES:
            response.success, response.message = False, f'At the limit of {MAX_OBSTACLES} obstacles'
            return response
        radius = round(self.rng.uniform(MIN_RADIUS, MAX_RADIUS), 2)
        spot = find_spot(self.rng, self.city, radius, self.drone, self.person, self.obstacles, self.current_route())
        if spot is None:
            response.success, response.message = False, 'No free spot found for an obstacle'
            return response
        name = f'random_obstacle_{self.next_id}'
        shape = self.rng.choice(('cylinder', 'box'))
        h = round(self.rng.uniform(MIN_HEIGHT, MAX_HEIGHT), 1)
        sdf = obstacle_sdf(name, spot[0], spot[1], radius, h, shape)
        if not self.gz_service('create', 'gz.msgs.EntityFactory', f'sdf: "{sdf}"'):
            response.success, response.message = False, 'Gazebo did not create the obstacle'
            return response
        self.next_id += 1
        self.obstacles.append({'name': name, 'x': spot[0], 'y': spot[1], 'radius': radius, 'h': h, 'shape': shape})
        self.publish_list()
        self.get_logger().info(f'{name}: {shape} r {radius} m, {h} m tall, at ENU ({spot[0]:.1f}, {spot[1]:.1f})')
        response.success, response.message = True, f'Obstacle added ({len(self.obstacles)} in the world)'
        return response

    def on_clear(self, _request, response):
        failed = [o for o in self.obstacles
                  if not self.gz_service('remove', 'gz.msgs.Entity', f'name: "{o["name"]}" type: MODEL')]
        removed = len(self.obstacles) - len(failed)
        self.obstacles = failed
        self.publish_list()
        response.success = not failed
        response.message = (f'Removed {removed} obstacle(s). The drone forgets them within 30 s.' if not failed
                            else f'Removed {removed}, could not remove {len(failed)}')
        return response


def main():
    rclpy.init()
    node = ObstacleSpawner()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
