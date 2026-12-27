"""Training data for the radar network: radar points of all scenes, marked as vehicle or not.

The radar files are read directly from the downloaded .tgz archives, nothing is unpacked.
The answers come from the human labels: is the point inside a labelled vehicle?
"""
import re
import tarfile
from collections.abc import Iterable, Iterator
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from brakeguard.data.label_tables import SceneLabels
from brakeguard.data.lead_vehicle import ego_motion
from brakeguard.data.traffic import Traffic
from brakeguard.perception.fusion import VALID_STATES

POINT = np.dtype([("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("kind", "i1"), ("id", "<i2"), ("rcs", "<f4"),
                  ("vx_raw", "<f4"), ("vy_raw", "<f4"), ("vx", "<f4"), ("vy", "<f4"), ("valid", "i1"),
                  ("ambiguous", "i1"), ("x_rms", "i1"), ("y_rms", "i1"), ("state", "i1"), ("pdh0", "i1"),
                  ("vx_rms", "i1"), ("vy_rms", "i1")])
COLUMNS = ["x", "y", "rcs", "vx", "vy", "kind"]
MARGIN_M = 0.5              # radar points can lie a little outside of the vehicle
UNSURE_M = 1.5              # points between the two limits are not used
OTHER, VEHICLE, UNSURE = 0, 1, 2
FILE_NAME = re.compile(r"__RADAR_FRONT__(\d+)\.pcd$")


def read_points(raw: bytes) -> np.ndarray:
    """Valid points of one radar file as (N, 6). Same filter as in perception/fusion.py."""
    header, _, body = raw.partition(b"DATA binary\n")
    count = int(re.search(rb"^POINTS (\d+)", header, re.M).group(1))
    if len(body) < count * POINT.itemsize:
        raise ValueError(f"Radar file is cut off: {len(body)} bytes for {count} points")
    points = np.frombuffer(body, POINT, count)
    points = points[np.isin(points["state"], VALID_STATES) & (points["ambiguous"] == 3) & ~np.isnan(points["x"])]
    return np.column_stack([points[c].astype(np.float32) for c in COLUMNS])


def useful_mask(points: np.ndarray) -> np.ndarray:
    """The part of the view that matters for braking: up to 100 m, and not far to the side."""
    x, side = points[:, 0], np.abs(points[:, 1])
    return (x > 0.5) & (x < 100) & (side < 25) & (side < x)


def useful(points: np.ndarray) -> np.ndarray:
    return points[useful_mask(points)]


def radar_files(archives: Iterable[Path]) -> Iterator[tuple[int, bytes]]:
    """Time in microseconds and content of every front radar file."""
    for archive in archives:
        with tarfile.open(archive, "r|gz") as tar:
            for member in tar:
                name = FILE_NAME.search(member.name)
                if name:
                    yield int(name.group(1)), tar.extractfile(member).read()


def answers(points: np.ndarray, vehicles: np.ndarray, sizes: np.ndarray) -> np.ndarray:
    """vehicles: (V, 3) x, y, yaw of the middle, seen from the radar. sizes: (V, 2) width, length."""
    result = np.zeros(len(points), dtype=np.int8)
    if len(vehicles) == 0 or len(points) == 0:
        return result
    dx, dy = points[:, None, 0] - vehicles[None, :, 0], points[:, None, 1] - vehicles[None, :, 1]
    c, s = np.cos(vehicles[:, 2]), np.sin(vehicles[:, 2])
    outside = np.maximum(np.abs(dx * c + dy * s) - sizes[:, 1] / 2, np.abs(-dx * s + dy * c) - sizes[:, 0] / 2)
    nearest = outside.min(axis=1)
    result[nearest <= UNSURE_M] = UNSURE
    result[nearest <= MARGIN_M] = VEHICLE
    return result


@dataclass
class RadarScene:
    name: str
    time: np.ndarray      # (R,) s
    speed: np.ndarray     # (R,) m/s
    turn: np.ndarray      # (R,) rad/s
    start: np.ndarray     # (R + 1,) first point of each measurement
    points: np.ndarray    # (P, 6)
    answer: np.ndarray    # (P,) OTHER, VEHICLE or UNSURE

    def measurement(self, i: int) -> slice:
        return slice(self.start[i], self.start[i + 1])


def mark_scene(scene: SceneLabels, clouds: dict[int, np.ndarray]) -> RadarScene:
    """clouds: points of each measurement, by time in microseconds. Every measurement must be there."""
    times = np.round(scene.ego[:, 0] * 1e6).astype(np.int64)
    missing = [t for t in times.tolist() if t not in clouds]
    if missing:
        raise KeyError(f"{scene.name}: {len(missing)} of {len(times)} radar files are missing")
    speed, _, turn = ego_motion(scene.ego)
    traffic = Traffic(scene, step_s=0.01)
    points, result, start = [], [], [0]
    for t, (now, x, y, yaw) in zip(times.tolist(), scene.ego):
        cloud = clouds[t]
        if len(traffic.numbers) and 0 <= now - traffic.start <= traffic.end:
            others = traffic.at(now - traffic.start)
            known = np.isfinite(others[:, 0])
            dx, dy = others[known, 0] - x, others[known, 1] - y
            seen = np.column_stack([dx * np.cos(yaw) + dy * np.sin(yaw) - scene.radar_x,
                                    -dx * np.sin(yaw) + dy * np.cos(yaw), others[known, 2] - yaw])
            mark = answers(cloud, seen, traffic.sizes[known])
        else:  # before the first or after the last label nobody knows the answer
            inside = 0 <= now - traffic.start <= traffic.end
            mark = np.full(len(cloud), OTHER if inside else UNSURE, dtype=np.int8)
        points.append(cloud)
        result.append(mark)
        start.append(start[-1] + len(cloud))
    return RadarScene(scene.name, scene.ego[:, 0] - scene.ego[0, 0], speed, turn, np.array(start),
                      np.concatenate(points).astype(np.float32), np.concatenate(result))


def save(path: Path, scenes: list[RadarScene]) -> None:
    data = {"names": np.array([s.name for s in scenes])}
    for n, s in enumerate(scenes):
        data |= {f"{k}{n}": getattr(s, k) for k in ("time", "speed", "turn", "start", "points", "answer")}
    np.savez_compressed(path, **data)


def load(path: Path) -> list[RadarScene]:
    with np.load(path) as data:
        return [RadarScene(str(name), *(data[f"{k}{n}"] for k in ("time", "speed", "turn", "start", "points", "answer")))
                for n, name in enumerate(data["names"])]
