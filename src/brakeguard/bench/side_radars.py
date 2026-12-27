"""Would real radars see a crossing vehicle in time? Compares the front radar with the two side radars.

The junction prediction (tracking/crossing.py) was tested with human labels. A real car needs a sensor
that sees the crossing vehicle. The front radar looks ahead, the side radars look exactly to the left and right.
"""
from dataclasses import dataclass

import numpy as np

from brakeguard.data.geometry import FRONT_M
from brakeguard.data.label_tables import SceneLabels
from brakeguard.data.lead_vehicle import ego_motion
from brakeguard.data.traffic import Traffic
from brakeguard.learning.radar_points import MARGIN_M
from brakeguard.tracking.crossing import SIDEWAYS_COS, crossing_target

CHANNELS = ("RADAR_FRONT", "RADAR_FRONT_LEFT", "RADAR_FRONT_RIGHT")
MIN_SPEED = 2.0           # m/s, of the crossing vehicle
AHEAD_M, ASIDE_M = 50.0, 40.0
MEMORY_S = 0.25           # a radar that saw the vehicle in this time still knows it


@dataclass
class Crossing:
    """One row for each crossing vehicle at each measurement of the front radar."""
    time: np.ndarray      # (N,) s
    vehicle: np.ndarray   # (N,) object number
    forward: np.ndarray   # (N,) m, from the front of our car to the middle of the vehicle
    aside: np.ndarray     # (N,) m, left is positive
    contact: np.ndarray   # (N,) would we touch it, if both go on like this?
    seen: np.ndarray      # (N, 3) by the front, left and right radar in the last 0.25 s


def to_car(points: np.ndarray, mount: list[float]) -> np.ndarray:
    """(N, 2) radar points, forward and left from the rear axle. mount: x, y, yaw of the radar."""
    x, y, yaw = mount
    c, s = np.cos(yaw), np.sin(yaw)
    return np.column_stack([x + c * points[:, 0] - s * points[:, 1], y + s * points[:, 0] + c * points[:, 1]])


def on_vehicle(points: np.ndarray, vehicles: np.ndarray, sizes: np.ndarray) -> np.ndarray:
    """For each vehicle: is at least one point inside its box, or up to 0.5 m beside it? vehicles: x, y, yaw."""
    if len(points) == 0:
        return np.zeros(len(vehicles), dtype=bool)
    dx, dy = points[:, None, 0] - vehicles[None, :, 0], points[:, None, 1] - vehicles[None, :, 1]
    c, s = np.cos(vehicles[:, 2]), np.sin(vehicles[:, 2])
    inside = ((np.abs(dx * c + dy * s) <= sizes[:, 1] / 2 + MARGIN_M) & (np.abs(-dx * s + dy * c) <= sizes[:, 0] / 2 + MARGIN_M))
    return inside.any(axis=0)


def look(scene: SceneLabels, clouds: dict[str, list[tuple[float, np.ndarray]]], mounts: dict[str, list[float]]) -> Crossing:
    """clouds: for each radar its measurements (time in s, (N, 2) points in radar coordinates), in the right order."""
    traffic = Traffic(scene, step_s=0.01)
    speed, _, turn = ego_motion(scene.ego)
    t_ego, yaw_ego = scene.ego[:, 0], np.unwrap(scene.ego[:, 3])
    last_seen = np.full((len(traffic.numbers), 3), -np.inf)

    def around(now: float) -> np.ndarray:
        """All vehicles seen from our car: forward, left, heading, forward speed, left speed."""
        x, y, yaw = (np.interp(now, t_ego, v) for v in (scene.ego[:, 1], scene.ego[:, 2], yaw_ego))
        others, c, s = traffic.at(now - traffic.start), np.cos(yaw), np.sin(yaw)
        dx, dy = others[:, 0] - x, others[:, 1] - y
        return np.column_stack([dx * c + dy * s, -dx * s + dy * c, others[:, 2] - yaw,
                                others[:, 3] * c + others[:, 4] * s, -others[:, 3] * s + others[:, 4] * c])

    events = sorted((t, k, i) for k, channel in enumerate(CHANNELS) for i, (t, _) in enumerate(clouds[channel]))
    rows = []
    for now, k, i in events:
        if not 0 <= now - traffic.start <= traffic.end or len(traffic.numbers) == 0:
            continue
        seen = around(now)
        points = to_car(clouds[CHANNELS[k]][i][1], mounts[CHANNELS[k]])
        hit = on_vehicle(points, seen, traffic.sizes)   # vehicles that are not known now have NaN and are never hit
        last_seen[hit, k] = now
        if k != 0:
            continue
        with np.errstate(invalid="ignore"):
            crossing = ((np.abs(np.cos(seen[:, 2])) < SIDEWAYS_COS) & (np.hypot(seen[:, 3], seen[:, 4]) > MIN_SPEED)
                        & (seen[:, 0] > 0) & (seen[:, 0] < AHEAD_M) & (np.abs(seen[:, 1]) < ASIDE_M))
        n = int(np.argmin(np.abs(t_ego - now)))
        curve = float(turn[n] / speed[n]) if speed[n] > 2.0 else 0.0
        contact = crossing_target(float(speed[n]), curve, seen, traffic.sizes) if speed[n] >= 1.0 else None
        for v in np.flatnonzero(crossing):
            rows.append((now, traffic.numbers[v], seen[v, 0] - FRONT_M, seen[v, 1], contact is not None and contact[1] == v,
                         *(now - last_seen[v] <= MEMORY_S)))
    table = np.array(rows, dtype=float).reshape(-1, 8)
    return Crossing(table[:, 0], table[:, 1].astype(int), table[:, 2], table[:, 3], table[:, 4] > 0, table[:, 5:] > 0)


def shares(parts: list[Crossing]) -> dict:
    """How often is a crossing vehicle seen by the front radar alone, by the side radars, and by at least one?"""
    aside, contact, seen = (np.concatenate([getattr(p, k) for p in parts]) for k in ("aside", "contact", "seen"))
    vehicle = np.concatenate([p.vehicle for p in parts])
    result = {}
    for name, part in {"all": np.ones(len(aside), bool), "0-10 m beside us": np.abs(aside) < 10,
                       "10-20 m beside us": (np.abs(aside) >= 10) & (np.abs(aside) < 20), "20-40 m beside us": np.abs(aside) >= 20,
                       "contact expected": contact}.items():
        here = seen[part]
        result[name] = dict(moments=int(part.sum()), vehicles=len(np.unique(vehicle[part])),
                            front=float(here[:, 0].mean()), side=float(here[:, 1:].any(axis=1).mean()),
                            together=float(here.any(axis=1).mean())) if part.any() else dict(moments=0, vehicles=0)
    return result
