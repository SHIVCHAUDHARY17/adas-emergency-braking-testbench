"""From single radar points to tracked objects.

1. Group points that are close together and move alike.
2. Connect the groups over time. An object counts after 3 hits, and is dropped after 4 misses.
"""
from dataclasses import dataclass, field

import numpy as np
from scipy.optimize import linear_sum_assignment
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components

from brakeguard.tracking.target_filter import TargetFilter

GROUP_SIZE = np.array([2.0, 1.2, 1.0])  # m forward, m sideways, m/s
GATE = np.array([3.0, 2.0, 3.0])        # largest step from one measurement to the next
CONFIRM_HITS, MAX_MISSES = 3, 4
SCORE_SHARE = 0.3                       # how much a new answer of the neural network counts


def usable(points: np.ndarray, max_side_m: float = 12.0, max_range_m: float = 100.0) -> np.ndarray:
    """Which points are in front of us and not far to the side?"""
    forward, left = points[0], points[1]
    return (forward > 0.5) & (forward < max_range_m) & (np.abs(left) < max_side_m) & (np.abs(left) < forward)


def usable_points(points: np.ndarray, max_side_m: float = 12.0, max_range_m: float = 100.0) -> np.ndarray:
    """nuScenes radar array (18, N) to (N, 3): forward, left, closing speed.

    Radar measures speed only along its line of sight. For an object that moves along our road
    the real closing speed is larger: divide by cos(angle) twice, because nuScenes stores the
    forward part of the line-of-sight speed.
    """
    forward, left, v_forward = points[0], points[1], points[6]
    keep = usable(points, max_side_m, max_range_m)
    forward, left = forward[keep], left[keep]
    cos_squared = forward**2 / (forward**2 + left**2)
    return np.column_stack([forward, left, -v_forward[keep] / cos_squared])


def group_numbers(points: np.ndarray) -> tuple[int, np.ndarray]:
    """How many objects, and to which one each point belongs."""
    if len(points) == 0:
        return 0, np.empty(0, dtype=int)
    apart = np.abs(points[:, None] - points[None]) / GROUP_SIZE
    near = coo_matrix(apart.max(axis=2) < 1.0)
    return connected_components(near, directed=False)


def group(points: np.ndarray) -> np.ndarray:
    """One row per object: nearest forward distance, middle sideways position, closing speed."""
    count, label = group_numbers(points)
    if count == 0:
        return np.empty((0, 3))
    return np.array([[p[:, 0].min(), np.median(p[:, 1]), np.median(p[:, 2])]
                     for p in (points[label == n] for n in range(count))])


@dataclass
class Track:
    number: int
    filter: TargetFilter
    state: np.ndarray  # forward, left, closing speed
    hits: int = 1
    misses: int = 0
    history: list = field(default_factory=list)
    vehicle: float = 0.0  # what the neural network thinks, smoothed over time. Above 0: a vehicle

    @property
    def confirmed(self) -> bool:
        return self.hits >= CONFIRM_HITS


class RadarTracker:
    def __init__(self, gap_sigma: float = 0.4, closing_sigma: float = 0.2, accel_sigma: float = 4.0):
        self._sigmas = (gap_sigma, closing_sigma, accel_sigma)
        self._time = None
        self._next = 0
        self.tracks: list[Track] = []

    def update(self, time_s: float, objects: np.ndarray, turn_rate: float,
               scores: np.ndarray | None = None) -> list[Track]:
        """scores: one number per object from the neural network, only if it is used."""
        dt = 0.0 if self._time is None else time_s - self._time
        self._time = time_s
        # Where should each object be now? It came closer, and our car turned.
        turn = turn_rate * dt
        for track in self.tracks:
            forward, left, closing = track.state
            forward -= closing * dt
            track.state = np.array([forward + left * turn, left - forward * turn, closing])

        matched_objects, matched_tracks = set(), set()
        if self.tracks and len(objects):
            apart = np.abs(np.array([t.state for t in self.tracks])[:, None] - objects[None]) / GATE
            cost = np.where(apart.max(axis=2) < 1.0, apart.sum(axis=2), 1e3)
            for i, j in zip(*linear_sum_assignment(cost)):
                if cost[i, j] < 1e3:
                    self._correct(self.tracks[i], time_s, objects[j])
                    if scores is not None:
                        self.tracks[i].vehicle += SCORE_SHARE * (float(scores[j]) - self.tracks[i].vehicle)
                    matched_tracks.add(i)
                    matched_objects.add(j)
        for i, track in enumerate(self.tracks):
            if i not in matched_tracks:
                track.misses += 1
                if not track.confirmed:
                    track.misses = MAX_MISSES  # an unconfirmed object gets no second chance
        self.tracks = [t for t in self.tracks if t.misses < MAX_MISSES and t.state[0] > 0]
        for j, found in enumerate(objects):
            if j not in matched_objects:
                track = Track(self._next, TargetFilter(*self._sigmas), found.copy())
                track.filter.update(time_s, found[0], found[2])
                track.vehicle = float(scores[j]) if scores is not None else 0.0
                self.tracks.append(track)
                self._next += 1
        return [t for t in self.tracks if t.confirmed]

    @staticmethod
    def _correct(track: Track, time_s: float, found: np.ndarray) -> None:
        forward, closing = track.filter.update(time_s, found[0], found[2])
        left = 0.6 * track.state[1] + 0.4 * found[1]
        track.state = np.array([forward, left, closing])
        track.hits += 1
        track.misses = 0
