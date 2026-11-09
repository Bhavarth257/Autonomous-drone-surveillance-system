"""
tracker.py — multi-person tracking on the ground plane.

Constant-velocity Kalman filter per person (state: north, east, v_north,
v_east), Hungarian assignment of detections to predicted positions. Tracks are
in world coordinates, so they survive camera and drone motion.
"""
from collections import deque

import numpy as np
from scipy.optimize import linear_sum_assignment

ACCEL_SIGMA = 1.2      # m/s^2: how sharply a person can change velocity
MEAS_SIGMA_BASE = 0.25  # m
MEAS_SIGMA_PER_M = 0.02  # m of position noise per metre of range
GATE_M = 2.5           # largest detection-to-prediction distance assigned
CONFIRM_HITS = 3       # updates before a track counts as a person
MAX_COAST_S = 2.0      # delete a track after this long without a detection
HISTORY_S = 8.0        # position history kept for GPS matching


class Track:
    def __init__(self, track_id, pos, t, sigma):
        self.id = track_id
        self.x = np.array([pos[0], pos[1], 0.0, 0.0])
        self.P = np.diag([sigma**2, sigma**2, 2.0**2, 2.0**2])
        self.t = t               # time of the filter state
        self.last_hit = t
        self.first_hit = t
        self.hits = 1
        self.confidence = 0.0
        self.box = (0.0, 0.0, 0.0, 0.0)
        self.appearance = None
        self.history = deque()   # (t, north, east)
        self.gps_score = None    # set by the target selector
        self.gps_evals = 0
        self._record(t)

    @property
    def confirmed(self):
        return self.hits >= CONFIRM_HITS

    @property
    def pos(self):
        return self.x[:2]

    @property
    def vel(self):
        return self.x[2:]

    @property
    def age(self):
        return self.t - self.first_hit

    def _record(self, t):
        self.history.append((t, float(self.x[0]), float(self.x[1])))
        while self.history and t - self.history[0][0] > HISTORY_S:
            self.history.popleft()

    def predict(self, t):
        dt = t - self.t
        if dt <= 0:
            return
        F = np.eye(4)
        F[0, 2] = F[1, 3] = dt
        # White-acceleration process noise
        q = ACCEL_SIGMA**2
        Q = q * np.array([[dt**4 / 4, 0, dt**3 / 2, 0],
                          [0, dt**4 / 4, 0, dt**3 / 2],
                          [dt**3 / 2, 0, dt**2, 0],
                          [0, dt**3 / 2, 0, dt**2]])
        self.x = F @ self.x
        self.P = F @ self.P @ F.T + Q
        self.t = t

    def update(self, pos, t, sigma):
        H = np.array([[1.0, 0, 0, 0], [0, 1.0, 0, 0]])
        S = H @ self.P @ H.T + np.eye(2) * sigma**2
        K = self.P @ H.T @ np.linalg.inv(S)
        self.x = self.x + K @ (np.asarray(pos) - H @ self.x)
        self.P = (np.eye(4) - K @ H) @ self.P
        self.last_hit = t
        self.hits += 1
        self._record(t)

    def position_at(self, t):
        """Recorded position nearest time t, or None without history near it."""
        if not self.history:
            return None
        best = min(self.history, key=lambda h: abs(h[0] - t))
        return None if abs(best[0] - t) > 0.5 else np.array(best[1:])


class Detection:
    """A person on the ground: position, range, detector data, appearance."""

    def __init__(self, pos, rng, confidence=0.0, box=(0.0, 0.0, 0.0, 0.0), appearance=None):
        self.pos = np.asarray(pos, dtype=float)
        self.range = rng
        self.confidence = confidence
        self.box = box
        self.appearance = appearance


def measurement_sigma(rng):
    return MEAS_SIGMA_BASE + MEAS_SIGMA_PER_M * rng


class MultiPersonTracker:
    def __init__(self):
        self.tracks = []
        self._next_id = 1

    def update(self, detections, t):
        """Advance every track to time t and fold in this frame's detections."""
        for tr in self.tracks:
            tr.predict(t)

        unmatched = set(range(len(detections)))
        if self.tracks and detections:
            cost = np.array([[np.linalg.norm(tr.pos - d.pos) for d in detections] for tr in self.tracks])
            for ti, di in zip(*linear_sum_assignment(cost)):
                if cost[ti, di] <= GATE_M:
                    self._apply(self.tracks[ti], detections[di], t)
                    unmatched.discard(di)

        for di in sorted(unmatched):
            d = detections[di]
            tr = Track(self._next_id, d.pos, t, measurement_sigma(d.range))
            tr.confidence, tr.box, tr.appearance = d.confidence, d.box, d.appearance
            self.tracks.append(tr)
            self._next_id += 1

        self.tracks = [tr for tr in self.tracks if t - tr.last_hit <= MAX_COAST_S]

    @staticmethod
    def _apply(tr, d, t):
        tr.update(d.pos, t, measurement_sigma(d.range))
        tr.confidence, tr.box = d.confidence, d.box
        if d.appearance is not None:
            tr.appearance = d.appearance if tr.appearance is None else 0.9 * tr.appearance + 0.1 * d.appearance

    def get(self, track_id):
        return next((tr for tr in self.tracks if tr.id == track_id), None)

    def confirmed(self):
        return [tr for tr in self.tracks if tr.confirmed]
