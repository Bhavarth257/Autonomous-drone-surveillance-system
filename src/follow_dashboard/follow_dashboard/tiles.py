"""
tiles.py — satellite map tiles for the dashboard, kept on disk.

The page only ever asks the dashboard for tiles (GET /tiles/z/x/y.jpg). A tile
already on disk is served straight away; any other is downloaded once and
kept. So the map works in the field without internet over any area that was
seen, or saved ahead with prefetch(), while there was internet.

Imagery: Esri World Imagery (no key needed). The attribution must stay visible
on the map. Python standard library only.
"""
import math
import os
import re
import threading
import time
import urllib.error
import urllib.request

TILE_URL = 'https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/{z}/{y}/{x}'
ATTRIBUTION = 'Imagery © Esri, Maxar, Earthstar Geographics, and the GIS User Community'
MAX_Z = 18                 # beyond this, many rural areas have no imagery
PREFETCH_ZOOMS = range(13, MAX_Z + 1)
MAX_PREFETCH_RADIUS_M = 2000
MAX_PREFETCH_TILES = 4000
FETCH_TIMEOUT_S = 6
OFFLINE_BACKOFF_S = 30     # after a failed download, don't try the network again for this long
PREFETCH_PAUSE_S = 0.05    # between downloads: be gentle with the tile server
USER_AGENT = 'follow-dashboard/0.1'
TILE_PATH = re.compile(r'^/tiles/(\d{1,2})/(\d{1,7})/(\d{1,7})\.jpg$')
MERCATOR_LAT = 85.05112878


def parse_tile_path(path):
    """'/tiles/z/x/y.jpg' -> (z, x, y), or None if it is not a valid tile."""
    m = TILE_PATH.match(path)
    if not m:
        return None
    z, x, y = (int(v) for v in m.groups())
    if not 0 <= z <= MAX_Z or x >= 2 ** z or y >= 2 ** z:
        return None
    return z, x, y


def tile_xy(lat, lon, z):
    """Web Mercator tile holding (lat, lon) at zoom z."""
    n = 2 ** z
    lat = max(-MERCATOR_LAT, min(MERCATOR_LAT, lat))
    x = int((lon + 180.0) / 360.0 * n)
    y = int((1.0 - math.asinh(math.tan(math.radians(lat))) / math.pi) / 2.0 * n)
    return min(max(x, 0), n - 1), min(max(y, 0), n - 1)


def tiles_around(lat, lon, radius_m, zooms=PREFETCH_ZOOMS):
    """Every (z, x, y) covering a square of +-radius_m around (lat, lon), coarse zooms first."""
    dlat = radius_m / 111320.0
    dlon = radius_m / (111320.0 * max(math.cos(math.radians(lat)), 0.01))
    out = []
    for z in zooms:
        x0, y0 = tile_xy(lat + dlat, lon - dlon, z)   # north-west corner
        x1, y1 = tile_xy(lat - dlat, lon + dlon, z)   # south-east corner
        out.extend((z, x, y) for x in range(x0, x1 + 1) for y in range(y0, y1 + 1))
    return out


def download(z, x, y, url=TILE_URL):
    """One tile from the server: bytes, or None if it has none. Raises OSError without a network."""
    req = urllib.request.Request(url.format(z=z, x=x, y=y), headers={'User-Agent': USER_AGENT})
    try:
        with urllib.request.urlopen(req, timeout=FETCH_TIMEOUT_S) as r:
            if not r.headers.get('Content-Type', '').startswith('image/'):
                return None
            return r.read()
    except urllib.error.HTTPError:
        return None  # the server answered: no tile there, not a network problem


class TileCache:
    def __init__(self, root, fetch=download, clock=time.monotonic):
        self.root = os.path.expanduser(root)
        self.fetch = fetch
        self.clock = clock
        self.offline_until = 0.0
        self.lock = threading.Lock()
        self.saved = sum(len(files) for _, _, files in os.walk(self.root)) if os.path.isdir(self.root) else 0
        self.job = {'running': False, 'done': 0, 'total': 0, 'failed': 0, 'message': ''}

    def path(self, z, x, y):
        return os.path.join(self.root, str(z), str(x), f'{y}.jpg')

    def has(self, z, x, y):
        return os.path.isfile(self.path(z, x, y))

    def get(self, z, x, y):
        """Tile bytes from disk, else downloaded and saved; None if neither is possible."""
        p = self.path(z, x, y)
        try:
            with open(p, 'rb') as f:
                return f.read()
        except FileNotFoundError:
            pass
        if self.clock() < self.offline_until:
            return None
        try:
            data = self.fetch(z, x, y)
        except OSError:
            self.offline_until = self.clock() + OFFLINE_BACKOFF_S
            return None
        if data:
            self._save(p, data)
        return data

    def _save(self, p, data):
        os.makedirs(os.path.dirname(p), exist_ok=True)
        tmp = f'{p}.{threading.get_ident()}.part'
        with open(tmp, 'wb') as f:
            f.write(data)
        os.replace(tmp, p)
        with self.lock:
            self.saved += 1

    def online(self):
        return self.clock() >= self.offline_until

    def status(self):
        with self.lock:
            return {'saved': self.saved, 'online': self.online(), 'job': dict(self.job),
                    'attribution': ATTRIBUTION}

    def prefetch(self, lat, lon, radius_m):
        """Save the area around (lat, lon) for offline use, in the background. Returns (ok, message)."""
        if not (math.isfinite(lat) and math.isfinite(lon)) or abs(lat) > MERCATOR_LAT or abs(lon) > 180:
            return False, 'Not a valid position'
        radius_m = max(100.0, min(float(radius_m), MAX_PREFETCH_RADIUS_M))
        tiles = tiles_around(lat, lon, radius_m)
        if len(tiles) > MAX_PREFETCH_TILES:
            return False, f'Too many tiles ({len(tiles)}): choose a smaller area'
        with self.lock:
            if self.job['running']:
                return False, 'Already saving an area'
            self.job = {'running': True, 'done': 0, 'total': len(tiles), 'failed': 0,
                        'message': f'Saving {radius_m:.0f} m around {lat:.5f}, {lon:.5f}'}
        self.offline_until = 0.0  # the operator asked: try the network now
        threading.Thread(target=self._run, args=(tiles,), daemon=True).start()
        return True, f'Saving {len(tiles)} tiles within {radius_m:.0f} m of {lat:.5f}, {lon:.5f}'

    def _run(self, tiles):
        for z, x, y in tiles:
            fresh = not self.has(z, x, y)
            ok = self.get(z, x, y) is not None
            with self.lock:
                self.job['done'] += 1
                self.job['failed'] += 0 if ok else 1
            if not self.online():
                with self.lock:
                    self.job['message'] = 'Stopped: no internet'
                    self.job['running'] = False
                return
            if fresh:
                time.sleep(PREFETCH_PAUSE_S)
        with self.lock:
            j = self.job
            j['message'] = (f'Saved: {j["total"] - j["failed"]} tiles'
                            + (f', {j["failed"]} not available' if j['failed'] else ''))
            j['running'] = False
