"""
imm_filter.py — Interacting Multiple Model (IMM) tracker at 120 Hz

Three motion models in image-space coordinates [x_px, y_px, vx, vy]:

  CV   — Constant Velocity:     ẋ = v
  CT   — Constant Turn:         ẋ = v·cos(ω·dt),  ẏ = v·sin(ω·dt)  (ω estimated)
  CAES — Constant Acceleration + Exponential Smoothing

State vector for CV and CAES: [x, y, vx, vy]          (4-dim)
State vector for CT:           [x, y, vx, vy, omega]   (5-dim, projected to 4 for mixing)

Image-space units throughout; depths are handled in target_estimator.

The IMM mixing, mode-conditioned filtering, and model-probability update
follow Bar-Shalom, Li & Kirubarajan, "Estimation with Applications to
Tracking and Navigation", Wiley 2001 (Chapter 11).

Public API:
  imm = IMMFilter(dt=1/120, ...)
  imm.init(x0, P0)
  imm.predict()
  imm.update(z)        # z: [x_px, y_px] measurement
  x_est, P_est, mu = imm.estimate()
"""

from __future__ import annotations
import numpy as np
from typing import Tuple


class IMMFilter:
    def __init__(
        self,
        dt: float = 1.0 / 120.0,
        # CV model noise (image-space px/s²)
        q_cv:  float = 50.0,
        # CT model noise
        q_ct:  float = 50.0,
        q_omega: float = 0.5,     # rad/s²
        # CAES model noise
        q_caes: float = 80.0,
        alpha_caes: float = 0.95, # exponential smoothing factor
        # Measurement noise (px)
        sigma_meas: float = 3.0,
        # Initial model probabilities
        mu0: Tuple[float, float, float] = (0.5, 0.25, 0.25),
        # Markov transition matrix (3×3, rows sum to 1)
        Pi: np.ndarray | None = None,
    ) -> None:
        self.dt = dt
        self._n_models = 3

        # Markov transition matrix
        if Pi is None:
            self._Pi = np.array([
                [0.90, 0.05, 0.05],
                [0.05, 0.90, 0.05],
                [0.05, 0.05, 0.90],
            ])
        else:
            self._Pi = np.asarray(Pi, dtype=float)

        # Model weights
        self._mu = np.array(mu0, dtype=float)
        self._mu /= self._mu.sum()

        # State and covariance per model (all 4-dim: [x, y, vx, vy])
        self._x: list[np.ndarray]  = [np.zeros(4)] * 3
        self._P: list[np.ndarray]  = [np.eye(4) * 1e4] * 3

        # CT model: 5-dim state (x, y, vx, vy, omega)
        self._x_ct  = np.zeros(5)
        self._P_ct  = np.eye(5) * 1e4

        # Measurement noise
        self._R = (sigma_meas ** 2) * np.eye(2)

        # Process noise matrices
        dt2 = dt ** 2 / 2.0
        G = np.array([[dt2, 0], [0, dt2], [dt, 0], [0, dt]])
        self._Q_cv   = q_cv   * (G @ G.T)
        self._Q_caes = q_caes * (G @ G.T)

        self._q_omega  = q_omega
        self._alpha    = alpha_caes

        # Measurement Jacobian (4-state models): observe x, y only
        self._H = np.array([[1, 0, 0, 0], [0, 1, 0, 0]], dtype=float)

        self._initialised = False

    # ── Initialisation ────────────────────────────────────────────────────────
    def init(self, z: np.ndarray, vx: float = 0.0, vy: float = 0.0) -> None:
        """Initialise all models from first detection."""
        x0 = np.array([z[0], z[1], vx, vy])
        P0 = np.diag([9.0, 9.0, 100.0, 100.0])
        for i in range(3):
            self._x[i] = x0.copy()
            self._P[i] = P0.copy()
        self._x_ct  = np.append(x0, 0.0)   # omega = 0
        self._P_ct  = np.block([
            [P0, np.zeros((4,1))],
            [np.zeros((1,4)), np.array([[0.1]])]
        ])
        self._initialised = True

    # ── IMM predict ───────────────────────────────────────────────────────────
    def predict(self) -> None:
        if not self._initialised:
            return

        # Step 1: mixing (interaction)
        mu_ij = self._mixing_probabilities()
        x_mix, P_mix = self._mixed_states(mu_ij)

        # Step 2: mode-conditioned prediction
        self._x[0], self._P[0] = self._cv_predict(x_mix[0], P_mix[0])
        self._x_ct, self._P_ct = self._ct_predict_full(
            np.append(x_mix[1], self._x_ct[4]),
            np.block([[P_mix[1], np.zeros((4,1))],
                      [np.zeros((1,4)), np.array([[self._P_ct[4,4]]])]]))
        # project CT to 4-dim
        self._x[1] = self._x_ct[:4]
        self._P[1] = self._P_ct[:4, :4]
        self._x[2], self._P[2] = self._caes_predict(x_mix[2], P_mix[2])

    # ── IMM update ────────────────────────────────────────────────────────────
    def update(self, z: np.ndarray) -> None:
        """z: 2-vector [x_px, y_px]"""
        if not self._initialised:
            self.init(z)
            return

        likelihoods = np.zeros(3)
        for i, (xi, Pi) in enumerate(zip(self._x, self._P)):
            z_hat = self._H @ xi
            S     = self._H @ Pi @ self._H.T + self._R
            innov = z - z_hat
            try:
                S_inv = np.linalg.inv(S)
                det_S = np.linalg.det(S)
                exponent = -0.5 * float(innov @ S_inv @ innov)
                likelihoods[i] = (np.exp(exponent) /
                                  np.sqrt((2 * np.pi) ** 2 * det_S + 1e-300))
            except np.linalg.LinAlgError:
                likelihoods[i] = 1e-300

            K = Pi @ self._H.T @ np.linalg.inv(S)
            self._x[i] = xi + K @ innov
            I_KH = np.eye(4) - K @ self._H
            self._P[i] = I_KH @ Pi @ I_KH.T + self._R[0,0] * (K @ K.T)

            if i == 1:  # CT: propagate correction to omega
                self._x_ct[:4] = self._x[1]
                self._P_ct[:4,:4] = self._P[1]

        # Update model probabilities
        c = self._mu @ likelihoods + 1e-300
        self._mu = (self._mu * likelihoods) / c

    # ── Fused estimate ────────────────────────────────────────────────────────
    def estimate(self) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
        """
        Returns:
          x_est: fused state [x, y, vx, vy]
          P_est: fused covariance [4,4]
          mu:    model probabilities [3]
        """
        if not self._initialised:
            return np.zeros(4), np.eye(4) * 1e4, self._mu.copy()

        x_est = sum(self._mu[i] * self._x[i] for i in range(3))
        P_est = np.zeros((4, 4))
        for i in range(3):
            dx = self._x[i] - x_est
            P_est += self._mu[i] * (self._P[i] + np.outer(dx, dx))
        return x_est, P_est, self._mu.copy()

    # ── Helpers ───────────────────────────────────────────────────────────────
    def _mixing_probabilities(self) -> np.ndarray:
        """μ_i|j = π_ij * μ_i / c_j"""
        c    = self._Pi.T @ self._mu + 1e-300
        mu_ij = (self._Pi * self._mu[:, None]) / c[None, :]
        return mu_ij  # shape [3,3], mu_ij[i,j] = prob model i given model j

    def _mixed_states(
        self, mu_ij: np.ndarray
    ) -> Tuple[list[np.ndarray], list[np.ndarray]]:
        x_mix, P_mix = [], []
        for j in range(3):
            xj = sum(mu_ij[i, j] * self._x[i] for i in range(3))
            Pj = np.zeros((4, 4))
            for i in range(3):
                dx = self._x[i] - xj
                Pj += mu_ij[i, j] * (self._P[i] + np.outer(dx, dx))
            x_mix.append(xj)
            P_mix.append(Pj)
        return x_mix, P_mix

    def _cv_predict(
        self, x: np.ndarray, P: np.ndarray
    ) -> Tuple[np.ndarray, np.ndarray]:
        dt = self.dt
        F  = np.array([
            [1, 0, dt,  0],
            [0, 1,  0, dt],
            [0, 0,  1,  0],
            [0, 0,  0,  1],
        ])
        return F @ x, F @ P @ F.T + self._Q_cv

    def _ct_predict_full(
        self, x5: np.ndarray, P5: np.ndarray
    ) -> Tuple[np.ndarray, np.ndarray]:
        """5-state CT model: [x, y, vx, vy, omega]."""
        dt = self.dt
        o  = x5[4]   # turn rate rad/s

        so, co = np.sin(o * dt), np.cos(o * dt)

        # Jacobian of CT dynamics w.r.t. state
        if abs(o) > 1e-6:
            F5 = np.array([
                [1, 0,  so/o,       -(1-co)/o,  0],
                [0, 1,  (1-co)/o,    so/o,       0],
                [0, 0,  co,         -so,          0],
                [0, 0,  so,          co,           0],
                [0, 0,  0,           0,            1],
            ])
            vx, vy = x5[2], x5[3]
            x5_new = np.array([
                x5[0] + vx * so/o - vy * (1-co)/o,
                x5[1] + vx * (1-co)/o + vy * so/o,
                vx * co - vy * so,
                vx * so + vy * co,
                o,
            ])
        else:
            F5 = np.array([
                [1, 0, dt, 0, 0],
                [0, 1, 0, dt, 0],
                [0, 0, 1,  0, 0],
                [0, 0, 0,  1, 0],
                [0, 0, 0,  0, 1],
            ])
            x5_new = F5 @ x5

        Q5 = np.zeros((5, 5))
        Q5[:4, :4] = self._Q_cv
        Q5[4, 4]   = self._q_omega * dt
        return x5_new, F5 @ P5 @ F5.T + Q5

    def _caes_predict(
        self, x: np.ndarray, P: np.ndarray
    ) -> Tuple[np.ndarray, np.ndarray]:
        """CAES: velocity updated with exponentially smoothed acceleration."""
        dt = self.dt
        # Store estimated acceleration from last velocity difference
        if not hasattr(self, '_a_caes'):
            self._a_caes = np.zeros(2)
        # Predict velocity with smoothed acceleration
        vx_new = x[2] + self._a_caes[0] * dt
        vy_new = x[3] + self._a_caes[1] * dt
        x_new  = np.array([
            x[0] + x[2] * dt + 0.5 * self._a_caes[0] * dt * dt,
            x[1] + x[3] * dt + 0.5 * self._a_caes[1] * dt * dt,
            vx_new,
            vy_new,
        ])
        F = np.array([
            [1, 0, dt,  0],
            [0, 1,  0, dt],
            [0, 0,  1,  0],
            [0, 0,  0,  1],
        ])
        return x_new, F @ P @ F.T + self._Q_caes

    def update_caes_accel(self, a: np.ndarray) -> None:
        """Update CAES acceleration estimate (call after each measurement)."""
        self._a_caes = (self._alpha * self._a_caes +
                        (1 - self._alpha) * a)
