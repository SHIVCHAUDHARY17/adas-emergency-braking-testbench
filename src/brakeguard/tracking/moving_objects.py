"""Follows moving objects in all directions with one radar, to predict crossing vehicles.

A radar measures speed only along its line of sight. A car that crosses in front of us moves mostly
across this line, so its real speed and direction are not in a single measurement. They come out of
the change of the position over time. An extended Kalman filter combines both.

Positions are kept over ground: our own movement is added up from speed and turn rate.
"""
from dataclasses import dataclass

import numpy as np
from scipy.optimize import linear_sum_assignment
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components

MOVING = 1.0                # m/s along the line of sight, slower points are ignored
SAME_M, SAME_SPEED = 2.5, 1.5   # points of one object: at most so far apart, in m and m/s
POSITION_SIGMA = 1.0        # m, the radar sees another part of the car every time
SPEED_SIGMA = 0.3           # m/s
ACCEL_SIGMA = 1.5           # m/s2
UNKNOWN_SPEED = 8.0         # m/s, possible speed across the line of sight at the beginning
GATE = 14.2                 # chi-square, 3 measured values, 99.7 %
MAX_MISSED_S = 0.35


@dataclass
class Moving:
    number: int
    state: np.ndarray       # x, y, speed x, speed y over ground
    cov: np.ndarray
    hits: int = 1
    last_seen: float = 0.0

    @property
    def speed_sigma(self) -> float:
        """How well is the speed known, in the worst direction?"""
        return float(np.sqrt(np.linalg.eigvalsh(self.cov[2:, 2:])[-1]))


def groups(points: np.ndarray) -> np.ndarray:
    """points: (N, 3) x, y, speed along the line of sight. One row for each object: the middle of its points."""
    if len(points) == 0:
        return np.empty((0, 3))
    apart = np.hypot(points[:, None, 0] - points[None, :, 0], points[:, None, 1] - points[None, :, 1])
    alike = np.abs(points[:, None, 2] - points[None, :, 2])
    count, number = connected_components(coo_matrix((apart < SAME_M) & (alike < SAME_SPEED)), directed=False)
    return np.array([points[number == n].mean(axis=0) for n in range(count)])


class MovingObjects:
    def __init__(self):
        self.objects: list[Moving] = []
        self._next = 0
        self._time = None
        self.x = self.y = self.yaw = 0.0    # our car over ground, rear axle

    def _drive(self, dt: float, speed: float, turn: float) -> None:
        self.x += speed * dt * np.cos(self.yaw + turn * dt / 2)
        self.y += speed * dt * np.sin(self.yaw + turn * dt / 2)
        self.yaw += turn * dt

    def update(self, now: float, points: np.ndarray, speed: float, turn: float, radar_x: float) -> None:
        """points: (N, 4) forward, left, and the speed over ground along the line of sight as a vector."""
        dt = 0.0 if self._time is None else now - self._time
        self._time = now
        self._drive(dt, speed, turn)
        move = np.eye(4)
        move[0, 2] = move[1, 3] = dt
        push = np.vstack([np.eye(2) * dt**2 / 2, np.eye(2) * dt])
        for o in self.objects:
            o.state, o.cov = move @ o.state, move @ o.cov @ move.T + push @ push.T * ACCEL_SIGMA**2

        c, s = np.cos(self.yaw), np.sin(self.yaw)
        radar = np.array([self.x + c * radar_x, self.y + s * radar_x])
        far = np.hypot(points[:, 0], points[:, 1]) + 1e-9
        along = (points[:, 2] * points[:, 0] + points[:, 3] * points[:, 1]) / far
        fast = np.abs(along) > MOVING
        ground = np.column_stack([radar[0] + c * points[:, 0] - s * points[:, 1],
                                  radar[1] + s * points[:, 0] + c * points[:, 1], along])[fast]
        found = groups(ground)

        cost = np.full((len(self.objects), len(found)), 1e6)
        results = {}
        for i, o in enumerate(self.objects):
            sight = o.state[:2] - radar
            sight = sight / (np.linalg.norm(sight) + 1e-9)
            h = np.array([[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, *sight]], dtype=float)
            spread = h @ o.cov @ h.T + np.diag([POSITION_SIGMA**2, POSITION_SIGMA**2, SPEED_SIGMA**2])
            inverse = np.linalg.inv(spread)
            for j, z in enumerate(found):
                off = z - h @ o.state
                distance = off @ inverse @ off
                if distance < GATE:
                    cost[i, j] = distance
                    results[i, j] = off, h, inverse
        used = set()
        if results:
            for i, j in zip(*linear_sum_assignment(cost)):
                if (i, j) in results:
                    (off, h, inverse), o = results[i, j], self.objects[i]
                    gain = o.cov @ h.T @ inverse
                    o.state, o.cov = o.state + gain @ off, (np.eye(4) - gain @ h) @ o.cov
                    o.hits, o.last_seen = o.hits + 1, now
                    used.add(j)
        self.objects = [o for o in self.objects if now - o.last_seen <= MAX_MISSED_S]
        for j, z in enumerate(found):
            if j not in used:
                sight = z[:2] - radar
                sight = sight / (np.linalg.norm(sight) + 1e-9)
                across = np.array([-sight[1], sight[0]])
                cov = np.zeros((4, 4))
                cov[:2, :2] = np.eye(2) * POSITION_SIGMA**2
                cov[2:, 2:] = np.outer(sight, sight) * SPEED_SIGMA**2 + np.outer(across, across) * UNKNOWN_SPEED**2
                self.objects.append(Moving(self._next, np.array([*z[:2], *(z[2] * sight)]), cov, last_seen=now))
                self._next += 1

    def around(self, min_hits: int, max_speed_sigma: float) -> tuple[np.ndarray, list[int]]:
        """Reliable objects as crossing.crossing_target needs them: forward, left, heading, forward speed, left speed."""
        chosen = [o for o in self.objects if o.hits >= min_hits and o.speed_sigma <= max_speed_sigma]
        if not chosen:
            return np.empty((0, 5)), []
        state = np.array([o.state for o in chosen])
        c, s = np.cos(self.yaw), np.sin(self.yaw)
        dx, dy, vx, vy = state[:, 0] - self.x, state[:, 1] - self.y, state[:, 2], state[:, 3]
        forward, left = vx * c + vy * s, -vx * s + vy * c
        return np.column_stack([dx * c + dy * s, -dx * s + dy * c, np.arctan2(left, forward), forward, left]), [o.number for o in chosen]
