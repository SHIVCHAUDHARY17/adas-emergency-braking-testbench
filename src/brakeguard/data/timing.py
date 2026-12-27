"""Time offset between the front radar and the front camera.

Works with the nuScenes tables alone. The radar and camera files are not needed.
"""
from dataclasses import dataclass

import numpy as np
from nuscenes.nuscenes import NuScenes


@dataclass
class SceneTiming:
    name: str
    samples: int
    mean_abs_ms: float
    max_abs_ms: float
    top_speed_kmh: float

    @property
    def worst_shift_m(self) -> float:
        """Distance the car covers at top speed during the largest offset."""
        return self.top_speed_kmh / 3.6 * self.max_abs_ms / 1000.0


def iter_samples(nusc: NuScenes, scene: dict):
    token = scene["first_sample_token"]
    while token:
        sample = nusc.get("sample", token)
        yield sample
        token = sample["next"]


def scene_timing(nusc: NuScenes, scene: dict) -> SceneTiming:
    offsets_ms, times_s, positions = [], [], []
    for sample in iter_samples(nusc, scene):
        cam = nusc.get("sample_data", sample["data"]["CAM_FRONT"])
        radar = nusc.get("sample_data", sample["data"]["RADAR_FRONT"])
        # nuScenes timestamps are in microseconds.
        offsets_ms.append((radar["timestamp"] - cam["timestamp"]) / 1000.0)
        pose = nusc.get("ego_pose", cam["ego_pose_token"])
        times_s.append(cam["timestamp"] / 1e6)
        positions.append(pose["translation"][:2])

    steps_m = np.linalg.norm(np.diff(np.array(positions), axis=0), axis=1)
    speeds_kmh = steps_m / np.diff(times_s) * 3.6
    absolute = np.abs(offsets_ms)
    return SceneTiming(
        name=scene["name"],
        samples=len(offsets_ms),
        mean_abs_ms=float(absolute.mean()),
        max_abs_ms=float(absolute.max()),
        top_speed_kmh=float(speeds_kmh.max()),
    )
