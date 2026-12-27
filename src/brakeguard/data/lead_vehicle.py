"""Finds the vehicle ahead in our path from the nuScenes labels.

Labels exist twice per second. Between two labels we interpolate, so we get a value
at every real radar measurement time (about 13 per second).
"""
from dataclasses import dataclass

import numpy as np

from brakeguard.data.label_tables import SceneLabels

EGO_HALF_WIDTH_M = 0.9     # Renault Zoe, about 1.8 m wide
MIN_OVERLAP_M = 0.3        # how far a vehicle must reach into our path
MAX_RANGE_M = 100.0
MAX_LABEL_GAP_S = 1.1      # do not interpolate over more than one missing label
ONCOMING_SPEED = -1.0      # m/s: faster towards us counts as oncoming traffic


@dataclass
class LeadTrack:
    """One row per radar measurement. gap is NaN when no vehicle is in our path."""
    name: str
    time: np.ndarray
    ego_speed: np.ndarray
    ego_accel: np.ndarray
    gap: np.ndarray
    closing: np.ndarray
    lead: np.ndarray  # object number, -1 if none


def _slope(t: np.ndarray, values: np.ndarray, half_window_s: float) -> np.ndarray:
    """Change per second, measured over a window around each time."""
    a, b = np.clip(t - half_window_s, t[0], t[-1]), np.clip(t + half_window_s, t[0], t[-1])
    return (np.interp(b, t, values) - np.interp(a, t, values)) / np.maximum(b - a, 1e-6)


def ego_motion(ego: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Forward speed, acceleration and turn rate from the positions."""
    t, yaw = ego[:, 0], np.unwrap(ego[:, 3])
    vx, vy = _slope(t, ego[:, 1], 0.25), _slope(t, ego[:, 2], 0.25)
    speed = vx * np.cos(yaw) + vy * np.sin(yaw)
    return speed, _slope(t, speed, 0.25), _slope(t, yaw, 0.25)


def outline(width: float, length: float, points_per_side: int = 24) -> np.ndarray:
    """Points around a box, seen from its centre: (forward, left)."""
    f = np.linspace(-1, 1, points_per_side)
    one = np.ones(points_per_side)
    sides = [np.column_stack([f, one]), np.column_stack([f, -one]),
             np.column_stack([one, f]), np.column_stack([-one, f])]
    return np.vstack(sides) * [length / 2, width / 2]


def distance_along_path(forward: np.ndarray, left: np.ndarray, curve: np.ndarray,
                        half_width: float = EGO_HALF_WIDTH_M - MIN_OVERLAP_M) -> np.ndarray:
    """Distance to the first box point inside our path. Infinite if no point is inside.

    forward, left: (times, points) seen from our rear axle. curve: 1 / radius, left is positive.
    On a curve the path is a circle around (0, radius).
    """
    straight = np.abs(curve) < 1e-4
    k = np.where(straight, 1.0, curve)[:, None]
    radius, side = 1.0 / np.abs(k), np.sign(k)
    to_centre = radius - side * left
    off_path = np.where(straight[:, None], np.abs(left), np.abs(np.hypot(forward, to_centre) - radius))
    along = np.where(straight[:, None], forward, radius * np.arctan2(forward, to_centre))
    inside = (off_path < half_width) & (forward > 0)
    return np.where(inside, along, np.inf).min(axis=1)


def lead_track(scene: SceneLabels) -> LeadTrack:
    t, x, y, yaw = scene.ego.T
    speed, accel, turn = ego_motion(scene.ego)
    # Curve of our path. Below 2 m/s the turn rate says little, so we assume straight.
    curve = np.where(speed > 2.0, turn / np.maximum(speed, 2.0), 0.0)
    gap, closing, lead = np.full(len(t), np.inf), np.full(len(t), np.nan), np.full(len(t), -1)

    for number in np.unique(scene.objects[:, 1]):
        rows = scene.objects[scene.objects[:, 1] == number]
        rows = rows[np.argsort(rows[:, 0])]
        if len(rows) < 2:
            continue
        lt = scene.sample_times[rows[:, 0].astype(int)]
        ox, oy, oyaw = np.interp(t, lt, rows[:, 2]), np.interp(t, lt, rows[:, 3]), np.interp(
            t, lt, np.unwrap(rows[:, 4]))
        nxt = np.clip(np.searchsorted(lt, t), 1, len(lt) - 1)
        known = (t >= lt[0]) & (t <= lt[-1]) & (lt[nxt] - lt[nxt - 1] <= MAX_LABEL_GAP_S)
        vx = np.interp(t, lt, _slope(lt, rows[:, 2], 0.5))
        vy = np.interp(t, lt, _slope(lt, rows[:, 3], 0.5))

        # Into the car's own view: forward and left, seen from the rear axle.
        dx, dy = ox - x, oy - y
        forward = dx * np.cos(yaw) + dy * np.sin(yaw)
        left = -dx * np.sin(yaw) + dy * np.cos(yaw)
        v_forward = vx * np.cos(yaw) + vy * np.sin(yaw)
        # The box outline, turned and placed in our view.
        turned = oyaw - yaw
        box = outline(rows[0, 5], rows[0, 6])
        point_forward = forward[:, None] + np.outer(np.cos(turned), box[:, 0]) - np.outer(np.sin(turned), box[:, 1])
        point_left = left[:, None] + np.outer(np.sin(turned), box[:, 0]) + np.outer(np.cos(turned), box[:, 1])
        distance = distance_along_path(point_forward, point_left, curve) - scene.radar_x
        chosen = (known & np.isfinite(distance) & (forward > 0) & (distance < MAX_RANGE_M)
                  & (v_forward > ONCOMING_SPEED) & (distance < gap))
        gap[chosen] = np.maximum(distance[chosen], 0.0)
        closing[chosen] = (speed - v_forward)[chosen]
        lead[chosen] = int(number)

    gap[np.isinf(gap)] = np.nan
    return LeadTrack(scene.name, t - t[0], speed, accel, gap, closing, lead)
