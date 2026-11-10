import math
import os
import random

import yaml

from follow_sim.obstacle_spawner import BUILDING_GAP_M, DRONE_CLEAR_M, OBSTACLE_GAP_M, PAD_CLEAR_M, \
    PERSON_CLEAR_M, ROUTE_SPREAD_M, find_spot, obstacle_sdf, route_ahead

with open(os.path.join(os.path.dirname(__file__), '..', 'config', 'city_map.yaml')) as f:
    CITY = yaml.safe_load(f)


def wall_distance(x, y, b):
    dx = max(b['x'] - b['sx'] / 2 - x, 0, x - b['x'] - b['sx'] / 2)
    dy = max(b['y'] - b['sy'] / 2 - y, 0, y - b['y'] - b['sy'] / 2)
    return math.hypot(dx, dy)


def test_spots_are_clear_of_everything():
    rng = random.Random(1)
    drone, person = (0.0, 0.0), (150.0, 5.0)
    others = [{'x': 96.0, 'y': 22.0, 'radius': 2.0}]
    route = [drone, person]
    for _ in range(300):
        spot = find_spot(rng, CITY, 1.5, drone, person, others, route)
        assert spot is not None
        assert all(wall_distance(*spot, b) >= 1.5 + BUILDING_GAP_M for b in CITY['buildings'])
        assert math.dist(spot, (CITY['pad']['x'], CITY['pad']['y'])) >= PAD_CLEAR_M + 1.5
        assert math.dist(spot, person) >= PERSON_CLEAR_M + 1.5
        assert math.dist(spot, drone) >= DRONE_CLEAR_M + 1.5
        assert math.dist(spot, (96.0, 22.0)) >= OBSTACLE_GAP_M + 3.5


def test_most_spots_are_near_the_route():
    # Along the street north of the middle row, where a route really can go.
    rng = random.Random(2)
    route = [(30.0, 22.0), (130.0, 22.0)]
    near = sum(abs(spot[1] - 22.0) <= ROUTE_SPREAD_M and 30.0 <= spot[0] <= 130.0
               for spot in (find_spot(rng, CITY, 1.0, route=route) for _ in range(300)))
    assert near / 300 > 0.5


def test_route_ahead_drops_what_is_behind_the_drone():
    route = [(0.0, 0.0), (100.0, 0.0), (100.0, 50.0)]
    assert route_ahead(route, (40.0, 3.0)) == [(40.0, 0.0), (100.0, 0.0), (100.0, 50.0)]
    assert route_ahead(route, (100.0, 20.0)) == [(100.0, 20.0), (100.0, 50.0)]
    assert route_ahead(route, None) == route


def test_no_route_still_places_obstacles():
    assert find_spot(random.Random(3), CITY, 1.0) is not None


def test_gives_up_when_nothing_is_free():
    # An existing "obstacle" so large that nothing can be placed anywhere near it.
    huge = [{'x': 100.0, 'y': 0.0, 'radius': 1000.0}]
    assert find_spot(random.Random(4), CITY, 1.0, others=huge, tries=50) is None


def test_sdf_fits_in_a_gz_text_proto_string():
    for shape in ('cylinder', 'box'):
        sdf = obstacle_sdf('random_obstacle_0', 1.0, 2.0, 1.5, 12.0, shape)
        assert '"' not in sdf and '\n' not in sdf
        assert "name='random_obstacle_0'" in sdf
        assert '<static>true</static>' in sdf
