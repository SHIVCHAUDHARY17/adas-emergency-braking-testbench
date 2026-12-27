"""Real radar without a camera, on many scenes: with and without the own neural network.

The images of the large dataset are not on the disk, but the radar points are (learning/radar_points.py).
"""
from dataclasses import dataclass

import numpy as np

from brakeguard.data.lead_vehicle import ONCOMING_SPEED, LeadTrack
from brakeguard.learning.radar_net import RadarNet
from brakeguard.learning.radar_points import RadarScene
from brakeguard.perception.fusion import tracks_in_path
from brakeguard.perception.radar_tracks import RadarTracker, group, group_numbers

MAX_SIDE_M = 12.0   # as in radar_tracks.usable


@dataclass(frozen=True)
class Seen:
    """One radar object in our path."""
    gap: float
    closing: float
    number: int       # stays the same as long as the object is followed
    vehicle: float    # answer of the network, above 0: a vehicle


@dataclass(frozen=True)
class Rules:
    """Which of the objects in our path is the target?"""
    network: bool = False           # only what the network calls a vehicle
    ignore_oncoming: bool = False   # oncoming vehicles stay in their lane, the same rule as for the labels
    steady: int = 1                 # so many measurements in a row in our path before an object counts


def objects_of(points: np.ndarray, speed: float) -> tuple[np.ndarray, np.ndarray]:
    """Forward, left and closing speed of each near point, and which points these are.

    The saved points have the speed over ground along the line of sight. For an object that moves
    along our road: closing speed = own speed - speed over ground. See radar_tracks.usable_points.
    """
    near = np.abs(points[:, 1]) < MAX_SIDE_M
    x, y = points[near, 0], points[near, 1]
    over_ground = points[near, 3] * (x**2 + y**2) / x**2
    return np.column_stack([x, y, speed - over_ground]).astype(float), near


def objects_in_path(scene: RadarScene, speeds: np.ndarray, radar_x: float, weights: np.ndarray | bytes) -> list[list[Seen]]:
    """For each radar measurement: the objects in our path, nearest first. Nothing looks into the future."""
    net, tracker, result = RadarNet(weights), RadarTracker(), []
    for i, now in enumerate(scene.time):
        speed, turn = float(speeds[i]), float(scene.turn[i])
        points = scene.points[scene.measurement(i)]
        net.add(points, now - scene.time[i - 1] if i else 0.0, speed, turn)
        scores = np.full(len(points), np.nan)
        scores[:net.count] = net.scores()
        objects, near = objects_of(points, speed)
        count, number = group_numbers(objects)
        average = np.array([np.nan_to_num(np.mean(scores[near][number == n]), nan=-1.0) for n in range(count)])
        tracks = [t for t in tracker.update(now, group(objects), turn, average) if t.misses <= 2]
        curve = np.array([turn / speed if speed > 2.0 else 0.0])
        result.append([Seen(gap, closing, t.number, t.vehicle) for gap, closing, t in tracks_in_path(tracks, curve, radar_x)])
    return result


def choose_target(measurements: list[list[Seen]], speeds: np.ndarray, rules: Rules) -> tuple[np.ndarray, np.ndarray]:
    """Gap and closing speed of the target at every measurement. NaN means no target."""
    rows, in_a_row = [], {}
    for objects, speed in zip(measurements, speeds):
        if rules.ignore_oncoming:
            objects = [o for o in objects if speed - o.closing > ONCOMING_SPEED]
        in_a_row = {o.number: in_a_row.get(o.number, 0) + 1 for o in objects}
        target = next((o for o in objects if in_a_row[o.number] >= rules.steady and (o.vehicle > 0 or not rules.network)), None)
        rows.append((target.gap, target.closing) if target else (np.nan, np.nan))
    gap, closing = np.array(rows).reshape(-1, 2).T
    return gap, closing


def as_target(label: LeadTrack, gap: np.ndarray, closing: np.ndarray) -> LeadTrack:
    return LeadTrack(label.name, label.time, label.ego_speed, label.ego_accel, gap, closing, np.where(np.isfinite(gap), 0, -1))
