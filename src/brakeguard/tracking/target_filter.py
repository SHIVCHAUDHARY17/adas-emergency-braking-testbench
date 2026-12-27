"""Kalman filter for one target ahead. State: distance (gap) and closing speed.

Between two radar messages we assume a constant closing speed. Braking or
accelerating breaks this assumption, and `accel_sigma` says by how much.

`gap_drift_sigma` lets the filter doubt its own distance a little at every step. Without it,
a closing speed that is 8 % too low pulls the distance 1.3 m away from the measured one.
The crash finder found this (docs/bugs.md).
"""
import numpy as np


class TargetFilter:
    def __init__(self, gap_sigma: float, closing_sigma: float, accel_sigma: float, gap_drift_sigma: float = 0.1):
        self._noise = np.diag([gap_sigma**2, closing_sigma**2])
        self._accel_var = accel_sigma**2
        self._drift = np.diag([gap_drift_sigma**2, 0.0])
        self._state = None
        self._cov = None
        self._time = None

    def update(self, time_s: float, gap: float, closing: float) -> tuple[float, float]:
        measured = np.array([gap, closing])
        if self._state is None:
            self._state, self._cov = measured, self._noise.copy()
        else:
            dt = time_s - self._time
            move = np.array([[1.0, -dt], [0.0, 1.0]])  # the gap shrinks by closing speed * dt
            effect = np.array([-0.5 * dt**2, dt])
            state = move @ self._state
            cov = move @ self._cov @ move.T + np.outer(effect, effect) * self._accel_var + self._drift
            gain = cov @ np.linalg.inv(cov + self._noise)  # we measure both states directly
            self._state = state + gain @ (measured - state)
            self._cov = (np.eye(2) - gain) @ cov
        self._time = time_s
        return float(self._state[0]), float(self._state[1])
