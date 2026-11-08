"""
ivhe.py — Image-space Vehicle Homography Estimator (IVHE)

Implements the ESKF from HAWKEYE (Section III-A) that estimates the
interceptor's own rotation so image-space target motion can be separated
from camera ego-motion.

State: δθ ∈ ℝ³  (error rotation vector, small-angle ESKF)
Nominal: R_nom (3×3 SO(3)) — integrated from gyro at 500 Hz

IMU predict step (each gyroscope sample at dt_imu):
  ω_corr = ω_meas − bias_est
  R_nom  ← R_nom · Exp(ω_corr · dt_imu)
  P      ← F · P · Fᵀ + Q_imu      (F ≈ I − [ω_corr]ₓ dt)

Homography update step (each 30-Hz YOLO frame):
  Given G ∈ ℝ²ˣ² (2-D rotation/scale/shear from optical flow or feature
  matching), the residual ego-motion provides a bearing measurement of ΔR.
  This implementation uses the simplified yaw-component update from the paper
  (Eq. 14) since the interceptor flies in near-horizontal attitude.

  y   = extract_yaw_from_homography(G)       # scalar residual
  H   = [0, 0, 1] (yaw row of Jacobian)
  S   = H · P · Hᵀ + R_vis
  K   = P · Hᵀ / S
  δθ  += K · y
  P   = (I − K·H) · P                        # simplified; use Joseph form below
  R_nom ← R_nom · Exp(δθ)
  δθ  = 0  (reset after injection)

Public API:
  ivhe = IVHE(f_x, f_y)
  ivhe.predict(omega_rad_s, dt_s)             # call at IMU rate
  ivhe.update_homography(G_2x2, dt_vis)       # call at camera rate
  R = ivhe.R_nom                              # current nominal rotation SO(3)
"""

from __future__ import annotations
import numpy as np


def _skew(v: np.ndarray) -> np.ndarray:
    """3×3 skew-symmetric matrix from a 3-vector."""
    return np.array([
        [0.0,  -v[2],  v[1]],
        [v[2],   0.0, -v[0]],
        [-v[1],  v[0],  0.0],
    ])


def _exp_so3(phi: np.ndarray) -> np.ndarray:
    """SO(3) exponential map (Rodrigues)."""
    angle = np.linalg.norm(phi)
    if angle < 1e-10:
        return np.eye(3) + _skew(phi)
    axis  = phi / angle
    K     = _skew(axis)
    return np.eye(3) + np.sin(angle) * K + (1.0 - np.cos(angle)) * (K @ K)


class IVHE:
    """Image-space Vehicle Homography Estimator (ESKF)."""

    def __init__(
        self,
        f_x: float = 763.0,
        f_y: float = 763.0,
        # IMU noise (BMI270 specs)
        sigma_omega: float = 1.65e-3,   # rad/s
        sigma_bias:  float = 1e-5,      # rad/s²  (gyro bias random walk)
        # Vision noise
        sigma_vis_yaw: float = 0.02,    # rad  (homography yaw residual std)
    ) -> None:
        self.f_x = f_x
        self.f_y = f_y

        # Nominal rotation (world→camera, or body NED→camera)
        self.R_nom = np.eye(3)

        # ESKF error state: [δθ_x, δθ_y, δθ_z]
        self._P   = 1e-6 * np.eye(3)      # error-state covariance
        self._bias = np.zeros(3)           # gyro bias estimate

        # Noise matrices
        self._Q_omega = (sigma_omega ** 2) * np.eye(3)
        self._Q_bias  = (sigma_bias  ** 2) * np.eye(3)
        self._R_vis   = (sigma_vis_yaw ** 2)

    # ── IMU predict ───────────────────────────────────────────────────────────
    def predict(self, omega: np.ndarray, dt: float) -> None:
        """
        Propagate nominal rotation and error covariance.
        omega: measured angular velocity (rad/s), shape [3]
        dt:    time step (s)
        """
        omega_corr = omega - self._bias

        # Nominal integration
        self.R_nom = self.R_nom @ _exp_so3(omega_corr * dt)

        # Error covariance propagation: F = I - [ω_corr]_× dt
        F = np.eye(3) - _skew(omega_corr) * dt
        self._P = F @ self._P @ F.T + self._Q_omega * dt

    # ── Homography update ─────────────────────────────────────────────────────
    def update_homography(self, G: np.ndarray) -> None:
        """
        Update ESKF with a 2×2 homography residual matrix G (from optical flow
        or feature matching between consecutive frames).
        Only the yaw component is used (paper Eq. 14).
        G: 2×2 rotation+scale matrix in image space
        """
        # Extract rotation angle from G (handle scale: G ≈ s·R(φ))
        # Use atan2 on off-diagonal elements
        phi = np.arctan2(G[1, 0] - G[0, 1], G[0, 0] + G[1, 1])

        # Measurement Jacobian: yaw only
        H = np.array([[0.0, 0.0, 1.0]])

        # Innovation
        y = phi

        # Innovation covariance
        S = float(H @ self._P @ H.T) + self._R_vis

        # Kalman gain
        K = (self._P @ H.T) / S   # shape [3, 1]

        # Error-state update
        delta_theta = K.flatten() * y

        # Covariance update (Joseph form for numerical stability)
        I_KH = np.eye(3) - np.outer(K.flatten(), H.flatten())
        self._P = I_KH @ self._P @ I_KH.T + (self._R_vis) * np.outer(K.flatten(), K.flatten())

        # Inject error state into nominal rotation and reset
        self.R_nom = self.R_nom @ _exp_so3(delta_theta)

    def reset(self) -> None:
        """Reset to identity — call on re-arm or large attitude discontinuity."""
        self.R_nom = np.eye(3)
        self._P    = 1e-6 * np.eye(3)
        self._bias = np.zeros(3)
