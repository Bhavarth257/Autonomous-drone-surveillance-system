import math

from follow_sim.geo import enu_to_geodetic, geodetic_to_enu

LAT0, LON0, ALT0 = 47.397971057728974, 8.546163739800146, 0.0


def test_roundtrip():
    for e, n, u in [(0, 0, 0), (150, 5, 0), (-300, 420, 12.5), (1000, -1000, 3)]:
        lat, lon, alt = enu_to_geodetic(e, n, u, LAT0, LON0, ALT0)
        e2, n2, u2 = geodetic_to_enu(lat, lon, alt, LAT0, LON0, ALT0)
        assert math.isclose(e, e2, abs_tol=1e-6)
        assert math.isclose(n, n2, abs_tol=1e-6)
        assert math.isclose(u, u2, abs_tol=1e-9)


def test_scale():
    # 1 deg of latitude ~ 111.2 km at 47 deg N
    lat, _, _ = enu_to_geodetic(0, 111_200, 0, LAT0, LON0, ALT0)
    assert abs((lat - LAT0) - 1.0) < 0.002
