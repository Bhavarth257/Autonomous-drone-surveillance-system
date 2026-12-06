import os

from follow_dashboard.dashboard_node import gps_to_ned, is_same_origin, load_map, obstacle_count

CITY_MAP = os.path.join(os.path.dirname(__file__), '..', '..', 'follow_sim', 'config', 'city_map.yaml')


def test_map_converted_to_ned():
    m = load_map(CITY_MAP)
    assert len(m['buildings']) == 30
    b_w = next(b for b in m['buildings'] if b['name'] == 'b_w')  # ENU x 30, y 0, 24 x 24
    assert (b_w['n0'], b_w['n1'], b_w['e0'], b_w['e1']) == (-12.0, 12.0, 18.0, 42.0)
    assert b_w['h'] == 35.0


def test_page_on_same_host_is_allowed():
    assert is_same_origin('http://localhost:8080', 'localhost:8080')
    assert is_same_origin('http://127.0.0.1:8080', '127.0.0.1:8080')


def test_other_sites_are_refused():
    assert not is_same_origin('https://evil.example', 'localhost:8080')
    assert not is_same_origin('http://localhost:9999', 'localhost:8080')
    assert not is_same_origin('http://evil.example:8080', 'evil.example:8080')  # DNS-rebinding shape


def test_non_browser_clients_are_allowed():
    assert is_same_origin(None, 'localhost:8080')


def test_gps_converts_to_metres_from_the_pad():
    m = load_map(CITY_MAP)['origin']
    n, e = gps_to_ned(m['lat'], m['lon'], m)
    assert abs(n) < 1e-6 and abs(e) < 1e-6
    n, e = gps_to_ned(m['lat'] + 0.001, m['lon'] + 0.002, m)  # about 111 m north, 151 m east at 47.4 N
    assert 110.0 < n < 112.0
    assert 149.0 < e < 153.0


def test_gps_is_relative_to_a_pad_away_from_the_origin():
    origin = {'lat': 47.0, 'lon': 8.0, 'x': 10.0, 'y': -5.0}
    n, e = gps_to_ned(47.0, 8.0, origin)
    assert (n, e) == (5.0, -10.0)


def test_obstacle_count_is_limited():
    assert obstacle_count('') == 1
    assert obstacle_count('count=5') == 5
    assert obstacle_count('count=500') == 10
    assert obstacle_count('count=-2') == 1
    assert obstacle_count('count=lots') == 1


def test_no_map_gives_just_the_pad():
    m = load_map('')
    assert m['buildings'] == [] and m['origin'] is None
    assert m['pad']['n'] == 0.0 and m['pad']['e'] == 0.0
