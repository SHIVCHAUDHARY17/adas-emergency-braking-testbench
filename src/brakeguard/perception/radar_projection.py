"""Puts front radar points onto the front camera image.

Radar and camera do not measure at the same moment, and the car moves in between. So each
point goes: radar -> car at radar time -> world -> car at camera time -> camera -> pixel.
"""
from dataclasses import dataclass

import numpy as np
from pyquaternion import Quaternion


@dataclass
class Pose:
    """Where something is: rotation and position."""
    rotation: np.ndarray  # 3x3
    position: np.ndarray  # 3

    @classmethod
    def from_record(cls, record: dict) -> "Pose":
        """From a nuScenes ego_pose or calibrated_sensor record."""
        return cls(Quaternion(record["rotation"]).rotation_matrix, np.array(record["translation"], dtype=float))

    def to_outside(self, points: np.ndarray) -> np.ndarray:
        """From this pose's own coordinates to the surrounding ones. points: (3, N)."""
        return self.rotation @ points + self.position[:, None]

    def to_inside(self, points: np.ndarray) -> np.ndarray:
        """The way back."""
        return self.rotation.T @ (points - self.position[:, None])


def project(points: np.ndarray, radar: Pose, car_at_radar: Pose, car_at_camera: Pose, camera: Pose,
            intrinsic: np.ndarray, width: int = 1600, height: int = 900) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """points: (3, N) in radar coordinates. Returns pixels (2, N), depth (N,) and which points are visible."""
    world = car_at_radar.to_outside(radar.to_outside(points))
    in_camera = camera.to_inside(car_at_camera.to_inside(world))
    depth = in_camera[2]
    pixels = np.asarray(intrinsic) @ in_camera
    pixels = pixels[:2] / np.where(depth > 0, depth, np.nan)
    with np.errstate(invalid="ignore"):
        visible = ((depth > 1.0) & (pixels[0] > 1) & (pixels[0] < width - 1)
                   & (pixels[1] > 1) & (pixels[1] < height - 1))
    return pixels, depth, visible


def project_sample(nusc, sample: dict, correct_motion: bool = True):
    """Project the front radar of one labelled moment. Needs the radar files."""
    from nuscenes.utils.data_classes import RadarPointCloud

    radar = nusc.get("sample_data", sample["data"]["RADAR_FRONT"])
    camera = nusc.get("sample_data", sample["data"]["CAM_FRONT"])
    cloud = RadarPointCloud.from_file(nusc.get_sample_data_path(radar["token"]))
    camera_mount = nusc.get("calibrated_sensor", camera["calibrated_sensor_token"])
    car_at_camera = Pose.from_record(nusc.get("ego_pose", camera["ego_pose_token"]))
    car_at_radar = Pose.from_record(nusc.get("ego_pose", radar["ego_pose_token"])) if correct_motion else car_at_camera
    return project(cloud.points[:3], Pose.from_record(nusc.get("calibrated_sensor", radar["calibrated_sensor_token"])),
                   car_at_radar, car_at_camera, Pose.from_record(camera_mount),
                   np.array(camera_mount["camera_intrinsic"]))
