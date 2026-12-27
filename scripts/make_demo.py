"""Makes a short video: camera image, detected vehicles, radar points and the controller's decision.

    python scripts/make_demo.py scene-1094
"""
import sys
from pathlib import Path

import cv2
import numpy as np
from nuscenes.nuscenes import NuScenes

from brakeguard.bench.replay import frames_of, run_frames
from brakeguard.bench.sensor_accuracy import as_track
from brakeguard.config import PROJECT_ROOT, load_data_config
from brakeguard.perception.fusion import SensorRun, read_radar
from brakeguard.perception.radar_projection import Pose, project

COLOURS = {0: (90, 170, 40), 1: (0, 170, 250), 2: (50, 50, 220)}  # BGR: calm, warning, braking
NAMES = {0: "OK", 1: "WARNING", 2: "BRAKING"}


def text(image, words, x, y, size=1.0, colour=(255, 255, 255), weight=2):
    cv2.putText(image, words, (x, y), cv2.FONT_HERSHEY_SIMPLEX, size, colour, weight, cv2.LINE_AA)


def main() -> None:
    name = sys.argv[1] if len(sys.argv) > 1 else "scene-1094"
    root, version = load_data_config()
    outputs = PROJECT_ROOT / "outputs"
    nusc = NuScenes(version=version, dataroot=str(root), verbose=False)
    scene = next(s for s in nusc.scene if s["name"] == name)
    first = nusc.get("sample", scene["first_sample_token"])["data"]

    def chain(channel):
        token, rows = first[channel], []
        while token:
            rows.append(nusc.get("sample_data", token))
            token = rows[-1]["next"]
        return rows
    radar, camera = chain("RADAR_FRONT"), chain("CAM_FRONT")
    with np.load(outputs / f"run_{name}.npz") as data:
        run = SensorRun(name, **{k: data[k] for k in data.files})
    with np.load(outputs / f"boxes_{name}.npz") as data:
        all_boxes = data["boxes"]
    decisions = {t: int(d) for t, d, _ in run_frames(frames_of(as_track(run, run.fused_gap, run.fused_closing)))}

    mount = Pose.from_record(nusc.get("calibrated_sensor", radar[0]["calibrated_sensor_token"]))
    record = nusc.get("calibrated_sensor", camera[0]["calibrated_sensor_token"])
    eye, intrinsic = Pose.from_record(record), np.array(record["camera_intrinsic"])
    radar_times = np.array([r["timestamp"] for r in radar]) / 1e6
    writer = cv2.VideoWriter(str(outputs / f"demo_{name}.mp4"), cv2.VideoWriter_fourcc(*"mp4v"), 12, (1280, 720))
    for i, image_record in enumerate(camera):
        now = image_record["timestamp"] / 1e6
        k = int(np.searchsorted(radar_times, now, side="right")) - 1
        if k < 0:
            continue
        image = cv2.imread(str(Path(nusc.dataroot) / image_record["filename"]))
        for x1, y1, x2, y2, _ in all_boxes[all_boxes[:, 0] == i][:, 1:]:
            cv2.rectangle(image, (int(x1), int(y1)), (int(x2), int(y2)), (230, 200, 60), 2)
        points = read_radar(Path(nusc.dataroot) / radar[k]["filename"])[:3]
        pixels, _, visible = project(points, mount, Pose.from_record(nusc.get("ego_pose", radar[k]["ego_pose_token"])),
                                     Pose.from_record(nusc.get("ego_pose", image_record["ego_pose_token"])),
                                     eye, intrinsic)
        for u, v in pixels[:, visible].T:
            cv2.circle(image, (int(u), int(v)), 6, (240, 90, 230), -1, cv2.LINE_AA)
        state = decisions.get(int(round(run.time[k] * 1000)) // 10 * 10, 0)
        cv2.rectangle(image, (0, 0), (1600, 90), (25, 25, 25), -1)
        cv2.rectangle(image, (0, 0), (300, 90), COLOURS[state], -1)
        text(image, NAMES[state], 30, 60, 1.4, weight=3)
        text(image, f"own speed {run.ego_speed[k] * 3.6:3.0f} km/h", 340, 58)
        gap = run.fused_gap[k]
        text(image, f"car ahead {gap:4.1f} m, closing {run.fused_closing[k] * 3.6:+.0f} km/h"
             if np.isfinite(gap) else "no confirmed car ahead", 760, 58)
        cv2.rectangle(image, (0, 850), (1600, 900), (25, 25, 25), -1)
        text(image, "pink: real radar points   blue: vehicles found by the camera   data: nuScenes by Motional, "
                    "non-commercial use", 20, 883, 0.75, weight=1)
        writer.write(cv2.resize(image, (1280, 720), interpolation=cv2.INTER_AREA))
    writer.release()
    print(f"outputs/demo_{name}.mp4")


if __name__ == "__main__":
    main()
