"""All labelled vehicles of a scene at any time, and crossing vehicles in recorded driving."""
from dataclasses import replace

import numpy as np

from brakeguard.data.geometry import FRONT_M
from brakeguard.data.label_tables import PEOPLE_FROM, SceneLabels
from brakeguard.data.lead_vehicle import (EGO_HALF_WIDTH_M, MAX_LABEL_GAP_S, MIN_OVERLAP_M, ONCOMING_SPEED,
                                         LeadTrack, _slope, distance_along_path, ego_motion, outline)
from brakeguard.tracking.crossing import crossing_target, more_urgent


def turn_rate(t: np.ndarray, label_times: np.ndarray, yaw: np.ndarray, window_s: float = 0.5) -> np.ndarray:
    """rad/s, only from the last half second. A real sensor cannot look into the future either."""
    yaw = np.unwrap(yaw)
    now, before = np.interp(t, label_times, yaw), np.interp(t - window_s, label_times, yaw)
    return (now - before) / np.clip(t - label_times[0], window_s / 2, window_s)


class Traffic:
    """All labelled vehicles of a scene on a fixed time grid."""

    def __init__(self, scene: SceneLabels, people: bool = False, step_s: float = 0.05, follow_turns: bool = False):
        self.follow_turns = follow_turns   # an idea that was tested and not adopted, see bench/turning.py
        labels = np.vstack([scene.objects, scene.people]) if people else scene.objects
        self.start, self.step = scene.sample_times[0], step_s
        self.grid = np.arange(0.0, scene.sample_times[-1] - scene.sample_times[0] + 1e-6, step_s)
        t = self.start + self.grid
        states, sizes, numbers = [], [], []
        for number in np.unique(labels[:, 1]):
            rows = labels[labels[:, 1] == number]
            rows = rows[np.argsort(rows[:, 0])]
            if len(rows) < 2:
                continue
            lt = scene.sample_times[rows[:, 0].astype(int)]
            nxt = np.clip(np.searchsorted(lt, t), 1, len(lt) - 1)
            known = (t >= lt[0]) & (t <= lt[-1]) & (lt[nxt] - lt[nxt - 1] <= MAX_LABEL_GAP_S)
            values = [np.interp(t, lt, rows[:, 2]), np.interp(t, lt, rows[:, 3]),
                      np.interp(t, lt, np.unwrap(rows[:, 4])), np.interp(t, lt, _slope(lt, rows[:, 2], 0.5)),
                      np.interp(t, lt, _slope(lt, rows[:, 3], 0.5)), turn_rate(t, lt, rows[:, 4])]
            states.append(np.where(known, np.array(values), np.nan))
            sizes.append(rows[0, 5:7])
            numbers.append(int(number))
        self.states = np.array(states).reshape(-1, 6, len(t))  # vehicle, (x, y, yaw, vx, vy, turn rate), time
        self.sizes = np.array(sizes).reshape(-1, 2)            # width, length
        self.reach = np.hypot(self.sizes[:, 0], self.sizes[:, 1]) / 2  # middle to corner
        self.numbers = np.array(numbers, dtype=int)
        self.person = self.numbers >= PEOPLE_FROM
        # People and two-wheelers get more care, but only if they are looked at as a group of their own.
        self.vulnerable = self.person | (np.isin(self.numbers, scene.two_wheelers) if people else False)
        self.outlines = [outline(w, l) for w, l in self.sizes]

    @property
    def end(self) -> float:
        return float(self.grid[-1])

    def at(self, t: float) -> np.ndarray:
        return self.states[:, :, min(int(round(t / self.step)), len(self.grid) - 1)]


def find_target(traffic: Traffic, others: np.ndarray, x: float, y: float, yaw: float, speed: float, curve: float,
                crossing: bool = True) -> tuple[float, float, int] | None:
    """Gap, closing speed and number of the most urgent vehicle or person. None if the way is free."""
    c, s = np.cos(yaw), np.sin(yaw)
    dx, dy = others[:, 0] - x, others[:, 1] - y
    forward, left = dx * c + dy * s, -dx * s + dy * c
    v_forward = others[:, 3] * c + others[:, 4] * s
    # Quick check first: can any corner of this box reach our path at all?
    if abs(curve) < 1e-4:
        beside = np.abs(left)
    else:
        beside = np.abs(np.hypot(forward, 1 / abs(curve) - np.sign(curve) * left) - 1 / abs(curve))
    with np.errstate(invalid="ignore"):
        # Oncoming cars stay in their lane. People may walk towards us in our own path.
        near = np.flatnonzero((forward > 0) & (forward < 110) & (np.abs(left) < 40)
                              & (beside < traffic.reach + EGO_HALF_WIDTH_M)
                              & ((v_forward > ONCOMING_SPEED) | traffic.person))
    best, path = (np.inf, 0.0, -1), np.array([curve])
    for i in near:
        turned, box = others[i, 2] - yaw, traffic.outlines[i]
        f = forward[i] + np.cos(turned) * box[:, 0] - np.sin(turned) * box[:, 1]
        l = left[i] + np.sin(turned) * box[:, 0] + np.cos(turned) * box[:, 1]
        half_width = EGO_HALF_WIDTH_M if traffic.vulnerable[i] else EGO_HALF_WIDTH_M - MIN_OVERLAP_M
        gap = distance_along_path(f[None], l[None], path, half_width)[0] - FRONT_M
        if gap < best[0]:
            best = (gap, speed - v_forward[i], int(traffic.numbers[i]))
    in_path = (max(best[0], 0.0), best[1], best[2]) if best[0] <= 100 else None
    if not crossing:
        return in_path
    seen = np.column_stack([forward, left, others[:, 2] - yaw, v_forward, -others[:, 3] * s + others[:, 4] * c])
    contact = crossing_target(speed, curve, seen, traffic.sizes, traffic.person, others[:, 5] if traffic.follow_turns else None)
    if contact is None:
        return in_path
    # We must stop before the contact point, which does not move: closing speed is our own speed.
    return more_urgent(in_path, (contact[0], speed, int(traffic.numbers[contact[1]])))


def track_with_people(scene: SceneLabels) -> LeadTrack:
    """Most urgent target at every radar measurement of a recorded drive, people included."""
    traffic = Traffic(scene, people=True)
    speed, accel, turn = ego_motion(scene.ego)
    curve = np.where(speed > 2.0, turn / np.maximum(speed, 2.0), 0.0)
    n = len(scene.ego)
    gap, closing, lead = np.full(n, np.nan), np.full(n, np.nan), np.full(n, -1)
    for i, (t, x, y, yaw) in enumerate(scene.ego):
        now = t - traffic.start
        if len(traffic.numbers) and 0 <= now <= traffic.end:
            found = find_target(traffic, traffic.at(now), x, y, yaw, float(speed[i]), float(curve[i]))
            if found:
                gap[i], closing[i], lead[i] = found
    return LeadTrack(scene.name, scene.ego[:, 0] - scene.ego[0, 0], speed, accel, gap, closing, lead)


def with_crossing(track: LeadTrack, scene: SceneLabels, follow_turns: bool = False) -> LeadTrack:
    """Replace the target where a crossing vehicle is more urgent than the vehicle ahead."""
    traffic = Traffic(scene, follow_turns=follow_turns)
    if len(traffic.numbers) == 0:
        return track
    speed, _, turn = ego_motion(scene.ego)
    curve = np.where(speed > 2.0, turn / np.maximum(speed, 2.0), 0.0)
    gap, closing, lead = track.gap.copy(), track.closing.copy(), track.lead.copy()
    for i, (t, x, y, yaw) in enumerate(scene.ego):
        now = t - traffic.start
        if speed[i] < 1.0 or now < 0 or now > traffic.end:
            continue
        others, c, s = traffic.at(now), np.cos(yaw), np.sin(yaw)
        dx, dy = others[:, 0] - x, others[:, 1] - y
        seen = np.column_stack([dx * c + dy * s, -dx * s + dy * c, others[:, 2] - yaw,
                                others[:, 3] * c + others[:, 4] * s, -others[:, 3] * s + others[:, 4] * c])
        contact = crossing_target(float(speed[i]), float(curve[i]), seen, traffic.sizes,
                                  turn=others[:, 5] if follow_turns else None)
        if contact is None:
            continue
        before = (gap[i], closing[i], lead[i]) if np.isfinite(gap[i]) else None
        gap[i], closing[i], lead[i] = more_urgent(before, (contact[0], speed[i], traffic.numbers[contact[1]]))
    return replace(track, gap=gap, closing=closing, lead=lead)
