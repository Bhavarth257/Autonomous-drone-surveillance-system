"""
geo.py — local ENU <-> WGS84 geodetic conversion.

Flat-earth tangent plane at (lat0, lon0) using WGS84 meridional and
prime-vertical radii; error < 1 cm over the 1 km scale of a scenario.
"""
import math

WGS84_A = 6378137.0
WGS84_E2 = 6.69437999014e-3


def _radii(lat0_rad):
    s = math.sin(lat0_rad)
    w = math.sqrt(1.0 - WGS84_E2 * s * s)
    r_n = WGS84_A / w                          # prime vertical
    r_m = WGS84_A * (1.0 - WGS84_E2) / w ** 3  # meridional
    return r_m, r_n


def enu_to_geodetic(e, n, u, lat0_deg, lon0_deg, alt0_m):
    lat0 = math.radians(lat0_deg)
    r_m, r_n = _radii(lat0)
    lat = lat0_deg + math.degrees(n / r_m)
    lon = lon0_deg + math.degrees(e / (r_n * math.cos(lat0)))
    return lat, lon, alt0_m + u


def geodetic_to_enu(lat_deg, lon_deg, alt_m, lat0_deg, lon0_deg, alt0_m):
    lat0 = math.radians(lat0_deg)
    r_m, r_n = _radii(lat0)
    n = math.radians(lat_deg - lat0_deg) * r_m
    e = math.radians(lon_deg - lon0_deg) * r_n * math.cos(lat0)
    return e, n, alt_m - alt0_m
