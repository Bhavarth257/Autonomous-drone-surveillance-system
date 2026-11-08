"""
circular_buffer.py — Fixed-size circular buffer for IMM state history.

Used to retroactively apply YOLOv8 detections (30 Hz) to the IMM state
that was current at the time the image was captured (~33 ms ago at 30 Hz).

Each slot stores:
  - timestamp (float, ROS time in seconds)
  - state vector (np.ndarray shape [4])  — [x, y, vx, vy] image-space
  - covariance matrix (np.ndarray shape [4,4])
  - model weights (np.ndarray shape [3]) — [w_CV, w_CT, w_CAES]

Usage:
  buf = CircularBuffer(capacity=64)
  buf.push(t, state, cov, weights)
  slot = buf.find_closest(t_query)  # returns closest slot by timestamp
"""

from __future__ import annotations
import numpy as np
from dataclasses import dataclass, field
from typing import Optional


@dataclass
class IMMSlot:
    timestamp: float
    state:   np.ndarray          # shape [4]
    cov:     np.ndarray          # shape [4,4]
    weights: np.ndarray          # shape [3]  (model probabilities)


class CircularBuffer:
    def __init__(self, capacity: int = 64) -> None:
        self._capacity = capacity
        self._buf: list[Optional[IMMSlot]] = [None] * capacity
        self._head = 0   # index of next write
        self._size = 0

    def push(self, t: float, state: np.ndarray,
             cov: np.ndarray, weights: np.ndarray) -> None:
        self._buf[self._head] = IMMSlot(
            timestamp=t,
            state=state.copy(),
            cov=cov.copy(),
            weights=weights.copy(),
        )
        self._head = (self._head + 1) % self._capacity
        self._size = min(self._size + 1, self._capacity)

    def find_closest(self, t: float) -> Optional[IMMSlot]:
        """Return the slot whose timestamp is closest to t."""
        if self._size == 0:
            return None
        best: Optional[IMMSlot] = None
        best_dt = float("inf")
        for i in range(self._size):
            idx = (self._head - 1 - i) % self._capacity
            slot = self._buf[idx]
            if slot is None:
                continue
            dt = abs(slot.timestamp - t)
            if dt < best_dt:
                best_dt = dt
                best = slot
        return best

    def latest(self) -> Optional[IMMSlot]:
        """Return the most recently pushed slot."""
        if self._size == 0:
            return None
        idx = (self._head - 1) % self._capacity
        return self._buf[idx]

    def __len__(self) -> int:
        return self._size
