import time

import pytest

from follow_dashboard.tiles import MAX_Z, TileCache, parse_tile_path, tile_xy, tiles_around


def test_tile_paths():
    assert parse_tile_path('/tiles/18/187432/112650.jpg') == (18, 187432, 112650)
    assert parse_tile_path('/tiles/0/0/0.jpg') == (0, 0, 0)
    assert parse_tile_path('/tiles/1/2/0.jpg') is None            # x past the edge of zoom 1
    assert parse_tile_path(f'/tiles/{MAX_Z + 1}/0/0.jpg') is None
    assert parse_tile_path('/tiles/3/../../etc/passwd') is None
    assert parse_tile_path('/tiles/3/1/1.png') is None


def test_tile_xy_known_values():
    assert tile_xy(0.0, 0.0, 0) == (0, 0)
    assert tile_xy(10.0, 10.0, 1) == (1, 0)      # north-east quarter
    assert tile_xy(-10.0, -10.0, 1) == (0, 1)    # south-west quarter
    # Zurich, zoom 15, worked by hand: x = 188.5456 / 360 * 2^15 = 17161.9,
    # y = (1 - ln(tan(lat) + sec(lat)) / pi) / 2 * 2^15 = 11472.4
    assert tile_xy(47.3977, 8.5456, 15) == (17161, 11472)
    assert tile_xy(89.9, 179.99, 4) == (15, 0)   # clamped to the Mercator square


def test_tiles_around_covers_the_area():
    tiles = tiles_around(47.3977, 8.5456, 500, zooms=[16, 17])
    z16 = [t for t in tiles if t[0] == 16]
    z17 = [t for t in tiles if t[0] == 17]
    assert tiles[0][0] == 16                      # coarse first
    assert 9 <= len(z16) <= 16                    # 1 km square, z16 tiles about 414 m wide here
    assert len(z17) > len(z16)
    assert (16,) + tile_xy(47.3977, 8.5456, 16) in z16


class FakeServer:
    def __init__(self):
        self.calls = 0
        self.up = True

    def __call__(self, z, x, y):
        self.calls += 1
        if not self.up:
            raise OSError('network unreachable')
        return b'jpeg %d %d %d' % (z, x, y)


def test_downloads_once_then_serves_from_disk(tmp_path):
    srv = FakeServer()
    cache = TileCache(tmp_path, fetch=srv)
    assert cache.get(5, 1, 2) == b'jpeg 5 1 2'
    assert cache.get(5, 1, 2) == b'jpeg 5 1 2'
    assert srv.calls == 1
    assert cache.status()['saved'] == 1
    # A new cache on the same folder finds it: works offline after a restart.
    srv.up = False
    again = TileCache(tmp_path, fetch=srv)
    assert again.get(5, 1, 2) == b'jpeg 5 1 2'
    assert again.status()['saved'] == 1


def test_offline_backs_off(tmp_path):
    now = [100.0]
    srv = FakeServer()
    srv.up = False
    cache = TileCache(tmp_path, fetch=srv, clock=lambda: now[0])
    assert cache.get(5, 1, 2) is None
    assert cache.get(5, 1, 3) is None
    assert srv.calls == 1                          # no second wait on a dead network
    assert not cache.status()['online']
    now[0] += 31
    srv.up = True
    assert cache.get(5, 1, 3) == b'jpeg 5 1 3'
    assert cache.status()['online']


def wait_job(cache):
    for _ in range(500):
        if not cache.status()['job']['running']:
            return cache.status()['job']
        time.sleep(0.01)
    pytest.fail('prefetch did not finish')


def test_prefetch_saves_the_area(tmp_path, monkeypatch):
    monkeypatch.setattr('follow_dashboard.tiles.PREFETCH_PAUSE_S', 0.0)
    srv = FakeServer()
    cache = TileCache(tmp_path, fetch=srv)
    ok, msg = cache.prefetch(47.3977, 8.5456, 150)
    assert ok, msg
    job = wait_job(cache)
    assert job['done'] == job['total'] > 0
    assert job['failed'] == 0
    assert cache.status()['saved'] == job['total']
    assert cache.has(MAX_Z, *tile_xy(47.3977, 8.5456, MAX_Z))


def test_prefetch_stops_without_internet(tmp_path, monkeypatch):
    monkeypatch.setattr('follow_dashboard.tiles.PREFETCH_PAUSE_S', 0.0)
    srv = FakeServer()
    srv.up = False
    cache = TileCache(tmp_path, fetch=srv)
    assert cache.prefetch(47.3977, 8.5456, 150)[0]
    job = wait_job(cache)
    assert job['message'] == 'Stopped: no internet'
    assert job['done'] == 1


def test_prefetch_refuses_bad_input(tmp_path):
    cache = TileCache(tmp_path, fetch=FakeServer())
    assert not cache.prefetch(float('nan'), 8.0, 500)[0]
    assert not cache.prefetch(95.0, 8.0, 500)[0]
