import os

from follow_dashboard.dashboard_node import is_same_origin, load_map

CITY_MAP = os.path.join(os.path.dirname(__file__), '..', '..', 'follow_sim', 'config', 'city_map.yaml')


def test_map_converted_to_ned():
    m = load_map(CITY_MAP)
    assert len(m['buildings']) == 10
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
