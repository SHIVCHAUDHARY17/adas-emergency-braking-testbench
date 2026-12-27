"""Can the real front radar predict a crash with a crossing vehicle? Compares it with the human labels."""
from dataclasses import dataclass, field

import numpy as np

from brakeguard.bench.replay import replay
from brakeguard.data.label_tables import SceneLabels
from brakeguard.data.lead_vehicle import LeadTrack, ego_motion
from brakeguard.data.traffic import Traffic
from brakeguard.tracking.crossing import crossing_target
from brakeguard.tracking.moving_objects import MovingObjects

USUAL_CAR = (1.9, 4.5)      # m, the radar does not measure the size
SAME_PLACE_M = 5.0          # radar object and labelled vehicle belong together up to this distance


@dataclass(frozen=True)
class Trust:
    """When do we believe a radar object?"""
    min_hits: int = 8
    max_speed_sigma: float = 1.5    # m/s, uncertainty of its speed
    min_speed: float = 2.0          # m/s, slower objects are ignored


@dataclass
class Junction:
    name: str
    km: float
    dangerous: dict = field(default_factory=dict)   # vehicle -> (first moment from labels, first moment from radar or None)
    alarms: int = 0             # separate predictions of the radar without a labelled vehicle on the way to us
    real_alarms: int = 0        # separate predictions with one
    warnings: int = 0           # what the controller would do in this normal driving
    brakings: int = 0
    events: list = field(default_factory=list)


def compare_scene(scene: SceneLabels, clouds: list[np.ndarray], trust: Trust) -> Junction:
    """clouds: for each measurement of the front radar (N, 4) points: forward, left, speed over ground as a vector."""
    speed, accel, turn = ego_motion(scene.ego)
    t = scene.ego[:, 0]
    result = Junction(scene.name, float(np.sum(speed[:-1] * np.diff(t)) / 1000))
    traffic, radar = Traffic(scene, step_s=0.01), MovingObjects()
    gap, closing = np.full(len(t), np.nan), np.full(len(t), np.nan)
    first_label, first_radar, alarmed = {}, {}, set()
    for i, (now, x, y, yaw) in enumerate(scene.ego):
        radar.update(now, clouds[i], float(speed[i]), float(turn[i]), scene.radar_x)
        curve = float(turn[i] / speed[i]) if speed[i] > 2.0 else 0.0
        known = len(traffic.numbers) and 0 <= now - traffic.start <= traffic.end
        if known:
            others, c, s = traffic.at(now - traffic.start), np.cos(yaw), np.sin(yaw)
            dx, dy = others[:, 0] - x, others[:, 1] - y
            seen = np.column_stack([dx * c + dy * s, -dx * s + dy * c, others[:, 2] - yaw,
                                    others[:, 3] * c + others[:, 4] * s, -others[:, 3] * s + others[:, 4] * c])
            contact = crossing_target(float(speed[i]), curve, seen, traffic.sizes)
            if contact:
                first_label.setdefault(int(traffic.numbers[contact[1]]), now)
        objects, numbers = radar.around(trust.min_hits, trust.max_speed_sigma)
        if len(objects):
            keep = np.hypot(objects[:, 3], objects[:, 4]) > trust.min_speed
            objects, numbers = objects[keep], [n for n, k in zip(numbers, keep) if k]
        contact = crossing_target(float(speed[i]), curve, objects, np.tile(USUAL_CAR, (len(objects), 1)))
        if contact is None:
            continue
        gap[i], closing[i] = contact[0], speed[i]
        place, number = objects[contact[1], :2], numbers[contact[1]]
        vehicle = None
        if known:
            distance = np.hypot(seen[:, 0] - place[0], seen[:, 1] - place[1])
            if np.isfinite(distance).any() and np.nanmin(distance) < SAME_PLACE_M:
                vehicle = int(traffic.numbers[np.nanargmin(distance)])
                first_radar.setdefault(vehicle, now)
        if number not in alarmed:
            if vehicle is None:
                result.alarms += 1
            else:
                result.real_alarms += 1
        alarmed.add(number)
    result.dangerous = {v: (first - t[0], first_radar[v] - t[0] if v in first_radar else None) for v, first in first_label.items()}
    track = LeadTrack(scene.name, t - t[0], speed, accel, gap, closing, np.where(np.isfinite(gap), 0, -1))
    result.events = [vars(e) for e in replay(track).events]
    result.warnings, result.brakings = (sum(e["decision"] == d for e in result.events) for d in ("WARN", "BRAKE"))
    return result
