"""Combines radar and camera into one target ahead.

Radar measures distance and speed well, but does not know what an object is: a traffic cone
or a barrier also gives points. The camera knows what a vehicle is, but guesses the distance.
So the radar gives the numbers, and the camera confirms that it is a vehicle.
"""
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from brakeguard.data.lead_vehicle import ONCOMING_SPEED, distance_along_path
from brakeguard.data.vehicle_signals import VehicleSignals
from brakeguard.perception.radar_projection import Pose, project
from brakeguard.perception.radar_tracks import RadarTracker, group, group_numbers, usable, usable_points

RADAR_PATH_HALF_WIDTH_M = 1.0   # radar points can lie anywhere on the back of a car
CAMERA_PATH_HALF_WIDTH_M = 0.9
# All states that the nuScenes documentation calls valid. The toolkit keeps only state 0.
VALID_STATES = [0x00, 0x04, 0x08, 0x09, 0x0A, 0x0B, 0x0C, 0x0F, 0x10, 0x11]
MAX_IMAGE_AGE_S = 0.25
DISTANCE_RATIO = (0.6, 1.7)     # camera and radar distance must roughly agree
FAR_M = 35.0                    # beyond this, the distance from the image is too rough to compare


@dataclass
class SensorRun:
    """One row per front radar measurement. NaN means no target."""
    name: str
    time: np.ndarray            # s from the start of the scene
    ego_speed: np.ndarray
    ego_accel: np.ndarray
    radar_gap: np.ndarray       # nearest radar object in our path, whatever it is
    radar_closing: np.ndarray
    camera_gap: np.ndarray      # nearest detected vehicle in our path, distance from the image, as sent on the CAN bus
    fused_gap: np.ndarray       # nearest radar object in our path that the camera calls a vehicle
    fused_closing: np.ndarray
    camera_alone_gap: np.ndarray | None = None  # the same without help from the radar: oncoming vehicles included
    # Only with the neural network: nearest radar object in our path that it calls a vehicle, without
    # a camera, and the same if either the camera or the network says so.
    net_gap: np.ndarray | None = None
    net_closing: np.ndarray | None = None
    either_gap: np.ndarray | None = None
    either_closing: np.ndarray | None = None


def ground_position(boxes: np.ndarray, camera: Pose, intrinsic: np.ndarray) -> np.ndarray:
    """Where the bottom middle of each box touches a flat road: forward, left from the rear axle."""
    if len(boxes) == 0:
        return np.empty((0, 2))
    pixel = np.column_stack([(boxes[:, 0] + boxes[:, 2]) / 2, boxes[:, 3], np.ones(len(boxes))])
    ray = camera.rotation @ np.linalg.inv(intrinsic) @ pixel.T
    with np.errstate(divide="ignore", invalid="ignore"):
        reach = np.where(ray[2] < -1e-3, -camera.position[2] / ray[2], np.nan)
    return (camera.position[:2, None] + ray[:2] * reach).T


def matching_boxes(pixel: np.ndarray, forward: float, boxes: np.ndarray, on_road: np.ndarray) -> np.ndarray:
    """In which vehicle boxes is this radar object, at a similar distance? One True or False for each box."""
    if len(boxes) == 0 or not np.isfinite(pixel).all():
        return np.zeros(len(boxes), dtype=bool)
    margin = 0.1 * (boxes[:, 2] - boxes[:, 0])
    inside = (pixel[0] > boxes[:, 0] - margin) & (pixel[0] < boxes[:, 2] + margin)
    with np.errstate(invalid="ignore"):
        ratio = on_road[:, 0] / forward
        similar = ((ratio > DISTANCE_RATIO[0]) & (ratio < DISTANCE_RATIO[1])) | ((forward > FAR_M) & ~(on_road[:, 0] < 0.6 * FAR_M))
    # A vehicle that is cut off at the lower image edge is very close. Its road contact is not visible.
    cut_off = (boxes[:, 3] > 885) & (forward < 12)
    return inside & (similar | cut_off)


def nearest_on_road(on_road: np.ndarray, curve: np.ndarray, radar_x: float) -> float:
    """Distance of the nearest vehicle from the image that stands in our path. NaN if there is none."""
    seen = on_road[np.isfinite(on_road).all(axis=1)]
    if len(seen) == 0:
        return np.nan
    nearest = (distance_along_path(seen[:, :1], seen[:, 1:], np.repeat(curve, len(seen)), CAMERA_PATH_HALF_WIDTH_M) - radar_x).min()
    return max(nearest, 0.0) if nearest < 100 else np.nan


def _records(nusc, scene: dict, channel: str) -> list[dict]:
    token = nusc.get("sample", scene["first_sample_token"])["data"][channel]
    rows = []
    while token:
        rows.append(nusc.get("sample_data", token))
        token = rows[-1]["next"]
    return rows


def read_radar(path: Path) -> np.ndarray:
    """Radar points of one measurement, with a wider filter than the toolkit's default."""
    from nuscenes.utils.data_classes import RadarPointCloud

    return RadarPointCloud.from_file(str(path), invalid_states=VALID_STATES, dynprop_states=list(range(8)),
                                     ambig_states=[3]).points


def tracks_in_path(tracks: list, curve: np.ndarray, radar_x: float) -> list[tuple]:
    """(distance, closing speed, track) of all radar objects in our path, nearest first."""
    in_path = []
    for track in tracks:
        forward, left, closing = track.state
        gap = distance_along_path(np.array([[forward + radar_x]]), np.array([[left]]), curve,
                                  RADAR_PATH_HALF_WIDTH_M)[0] - radar_x
        if np.isfinite(gap):
            in_path.append((max(gap, 0.0), closing, track))
    return sorted(in_path, key=lambda item: item[0])


def object_scores(net, cloud: np.ndarray, objects: np.ndarray, dt: float, speed: float, turn: float) -> np.ndarray:
    """Average answer of the neural network for each object. cloud: nuScenes radar array (18, N)."""
    from brakeguard.learning.radar_points import useful_mask

    points = cloud[[0, 1, 5, 8, 9, 3]].T
    seen = useful_mask(points)
    net.add(points[seen], dt, speed, turn)
    scores = np.full(len(points), np.nan)
    scores[np.flatnonzero(seen)[:net.count]] = net.scores()
    count, number = group_numbers(objects)
    return np.array([np.nan_to_num(np.nanmean(scores[usable(cloud)][number == n]), nan=-1.0) for n in range(count)])


def run_scene(nusc, scene: dict, signals: VehicleSignals, detections: Path, net=None,
              ignore_oncoming: bool = True) -> SensorRun:
    """Process one recorded scene in time order. Nothing here looks into the future.

    net: a RadarNet with weights, or None to work without the neural network.
    """
    radar_records, camera_records = _records(nusc, scene, "RADAR_FRONT"), _records(nusc, scene, "CAM_FRONT")
    with np.load(detections) as saved:
        image_times, all_boxes = saved["times"], saved["boxes"]
    radar_mount = Pose.from_record(nusc.get("calibrated_sensor", radar_records[0]["calibrated_sensor_token"]))
    camera_record = nusc.get("calibrated_sensor", camera_records[0]["calibrated_sensor_token"])
    camera, intrinsic = Pose.from_record(camera_record), np.array(camera_record["camera_intrinsic"])
    radar_x = radar_mount.position[0]

    tracker, rows = RadarTracker(), []
    start = before = radar_records[0]["timestamp"] / 1e6
    for record in radar_records:
        now = record["timestamp"] / 1e6
        speed, accel, turn = signals.at(now)
        curve = np.array([turn / speed if speed > 2.0 else 0.0])
        cloud = read_radar(Path(nusc.dataroot) / record["filename"])
        points = usable_points(cloud)
        scores = object_scores(net, cloud, points, now - before, speed, turn) if net else None
        before = now
        tracks = [t for t in tracker.update(now, group(points), turn, scores) if t.misses <= 2]

        i = int(np.searchsorted(image_times, now, side="right")) - 1
        boxes = np.empty((0, 4))
        if i >= 0 and now - image_times[i] <= MAX_IMAGE_AGE_S:
            boxes = all_boxes[all_boxes[:, 0] == i][:, 1:5]
        on_road = ground_position(boxes, camera, intrinsic)

        # Oncoming vehicles stay in their lane, the same rule as for the labels. The camera must not report
        # them either. Otherwise it would look as if the radar was blind.
        coming = [t for t in tracks if ignore_oncoming and speed - t.state[2] <= ONCOMING_SPEED]
        in_path = tracks_in_path([t for t in tracks if t not in coming], curve, radar_x)
        boxes_of, not_ours = None, np.zeros(len(boxes), dtype=bool)
        if tracks and len(boxes):
            car_then = Pose.from_record(nusc.get("ego_pose", record["ego_pose_token"]))
            car_image = Pose.from_record(nusc.get("ego_pose", camera_records[i]["ego_pose_token"]))

            def boxes_of(track):
                point = np.array([[track.state[0]], [track.state[1]], [0.0]])
                pixel, _, _ = project(point, radar_mount, car_then, car_image, camera, intrinsic)
                return matching_boxes(pixel[:, 0], track.state[0] + radar_x, boxes, on_road)
            for track in coming:
                not_ours |= boxes_of(track)

        radar = in_path[0][:2] if in_path else (np.nan, np.nan)
        fused = (np.nan, np.nan)
        by_net = next(((gap, closing) for gap, closing, track in in_path if net and track.vehicle > 0), (np.nan, np.nan))
        if boxes_of:
            fused = next(((gap, closing) for gap, closing, track in in_path if boxes_of(track).any()), fused)
        camera_gap, camera_alone = (nearest_on_road(on_road[chosen], curve, radar_x)
                                    for chosen in (~not_ours, np.ones(len(boxes), dtype=bool)))
        either = min(fused, by_net, key=lambda t: t[0] if np.isfinite(t[0]) else np.inf)
        rows.append((now - start, speed, accel, *radar, camera_gap, *fused, camera_alone, *by_net, *either))
    columns = np.array(rows).T
    return SensorRun(scene["name"], *(columns if net else columns[:9]))
