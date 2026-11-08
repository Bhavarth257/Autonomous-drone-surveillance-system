"""
imd.py — Image-space Mahalanobis Distance (IMD) gating + assignment

Implements data association between multiple detections and a single tracked
target using IMD as defined in the HAWKEYE paper (Section III-C):

  IMD(z, x, S) = (z − H·x)ᵀ · S⁻¹ · (z − H·x)

where:
  z ∈ ℝ²  = [x_px, y_px] detection
  x ∈ ℝ⁴  = [x, y, vx, vy] predicted state
  S ∈ ℝ²ˣ² = innovation covariance  H·P·Hᵀ + R

A detection is accepted if  IMD < gate_threshold  (chi-squared 2-dof).
Default gate = 9.21 (p=0.01, 2-dof chi-squared critical value).

When multiple detections pass gating, the one with lowest IMD is selected
(nearest-neighbour with Mahalanobis metric).

Public API:
  imd = IMD(gate_threshold=9.21)
  best_z = imd.associate(detections, x_pred, P_pred, H, R)
  # returns best detection [x_px, y_px] or None if no detection passes gate
"""

from __future__ import annotations
import numpy as np
from typing import List, Optional


class IMD:
    """Image-space Mahalanobis Distance gating and nearest-neighbour assignment."""

    def __init__(self, gate_threshold: float = 9.21) -> None:
        # 9.21 = chi2.ppf(0.99, df=2) — 99% gate
        self.gate = gate_threshold

    def associate(
        self,
        detections: List[np.ndarray],    # list of [x_px, y_px] arrays
        x_pred:     np.ndarray,           # predicted state [4]
        P_pred:     np.ndarray,           # predicted cov [4,4]
        H:          np.ndarray,           # measurement Jacobian [2,4]
        R:          np.ndarray,           # measurement noise [2,2]
    ) -> Optional[np.ndarray]:
        """
        Returns the best-matching detection (lowest IMD inside gate), or None.
        """
        if not detections:
            return None

        z_hat = H @ x_pred                     # [2]
        S     = H @ P_pred @ H.T + R           # [2,2]

        try:
            S_inv = np.linalg.inv(S)
        except np.linalg.LinAlgError:
            return None

        best_z   = None
        best_imd = float("inf")

        for z in detections:
            z = np.asarray(z, dtype=float)
            innov = z - z_hat
            imd   = float(innov @ S_inv @ innov)
            if imd < self.gate and imd < best_imd:
                best_imd = imd
                best_z   = z

        return best_z

    def gated_detections(
        self,
        detections: List[np.ndarray],
        x_pred:     np.ndarray,
        P_pred:     np.ndarray,
        H:          np.ndarray,
        R:          np.ndarray,
    ) -> List[np.ndarray]:
        """Return all detections that pass the gate (for diagnostics)."""
        if not detections:
            return []

        z_hat = H @ x_pred
        S     = H @ P_pred @ H.T + R
        try:
            S_inv = np.linalg.inv(S)
        except np.linalg.LinAlgError:
            return []

        return [z for z in detections
                if float((np.asarray(z) - z_hat) @ S_inv @ (np.asarray(z) - z_hat)) < self.gate]
