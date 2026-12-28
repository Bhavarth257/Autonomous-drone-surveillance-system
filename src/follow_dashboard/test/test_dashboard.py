import os

import math

from follow_dashboard.dashboard_node import (EventLog, RateMeter, finite, gps_to_ned, is_same_origin, load_map, ned_to_gps,
                                             nav_state_name, obstacle_count, quat_pitch_yaw_deg, query_number)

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


def test_query_numbers_are_parsed_and_checked():
    assert query_number('follow_distance=8.5', 'follow_distance') == 8.5
    assert query_number('id=-1', 'id', int) == -1
    assert query_number('', 'id', int) is None
    assert query_number('follow_alt=nan', 'follow_alt') is None
    assert query_number('follow_alt=inf', 'follow_alt') is None
    assert query_number('id=3.5', 'id', int) is None


def test_nan_becomes_none_for_json():
    assert finite(float('nan')) is None
    assert finite(None) is None
    assert finite(12.345, 1) == 12.3


def test_rate_counts_the_last_window():
    r = RateMeter(window=2.0)
    for i in range(40):
        r.tick(i * 0.1)            # 10 Hz for 4 s
    assert abs(r.rate(3.9) - 10.0) < 0.6
    assert r.rate(10.0) == 0.0     # gone quiet


def test_log_returns_only_new_entries():
    log = EventLog(size=3)
    for i in range(5):
        log.add('info', 'x', f'event {i}', now=float(i))
    assert [e['text'] for e in log.since(0)] == ['event 2', 'event 3', 'event 4']  # oldest dropped
    assert [e['text'] for e in log.since(4)] == ['event 4']


def test_log_dedupes_a_repeating_warning_even_when_its_numbers_change():
    log = EventLog()
    log.add('warn', 'mission', 'depth camera blind for 1.2 s: holding', now=0.0, dedupe=True)
    log.add('warn', 'mission', 'depth camera blind for 3.4 s: holding', now=2.0, dedupe=True)
    assert len(log.since(0)) == 1
    log.add('warn', 'mission', 'depth camera blind for 15.0 s: holding', now=12.0, dedupe=True)
    assert len(log.since(0)) == 2


def test_gimbal_quaternion_to_pitch_and_yaw():
    # yaw 90 deg then pitch -30 deg (down), ZYX order
    cy, sy = math.cos(math.radians(45)), math.sin(math.radians(45))
    cp, sp = math.cos(math.radians(-15)), math.sin(math.radians(-15))
    q = (cy * cp, -sy * sp, cy * sp, sy * cp)
    pitch, yaw = quat_pitch_yaw_deg(q)
    assert abs(pitch + 30.0) < 1e-6 and abs(yaw - 90.0) < 1e-6


def test_flight_mode_names():
    assert nav_state_name(14) == 'Offboard'
    assert nav_state_name(99) == 'mode 99'


def test_ned_to_gps_inverts_gps_to_ned():
    for origin in ({'lat': 47.3977, 'lon': 8.5456, 'x': 0.0, 'y': 0.0},
                   {'lat': 18.52, 'lon': 73.85, 'x': 12.0, 'y': -7.0}):
        for n, e in ((0.0, 0.0), (250.0, -400.0), (-900.0, 30.0)):
            lat, lon = ned_to_gps(n, e, origin)
            n2, e2 = gps_to_ned(lat, lon, origin)
            assert abs(n2 - n) < 1e-6 and abs(e2 - e) < 1e-6
