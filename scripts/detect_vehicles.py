"""Runs the camera detector on all front images of v1.0-mini and saves the boxes in outputs/.

Skips scenes that are already done. The model is downloaded once from the YOLOX project.
"""
import time
import urllib.request

import cv2
import numpy as np
from nuscenes.nuscenes import NuScenes

from brakeguard.config import PROJECT_ROOT, load_data_config
from brakeguard.perception.camera_detector import MODEL_URL, CameraDetector


def main() -> None:
    root, version = load_data_config()
    out = PROJECT_ROOT / "outputs"
    out.mkdir(exist_ok=True)
    model = out / "yolox_s.onnx"
    if not model.exists():
        urllib.request.urlretrieve(MODEL_URL, model)
    detector = CameraDetector(model)
    nusc = NuScenes(version=version, dataroot=str(root), verbose=False)
    for scene in nusc.scene:
        target = out / f"boxes_{scene['name']}.npz"
        if target.exists():
            continue
        start, times, boxes = time.time(), [], []
        token = nusc.get("sample", scene["first_sample_token"])["data"]["CAM_FRONT"]
        while token:
            record = nusc.get("sample_data", token)
            found = detector(cv2.imread(str(root / record["filename"])))
            times.append(record["timestamp"] / 1e6)
            boxes.append(np.column_stack([np.full(len(found), len(times) - 1), found]))
            token = record["next"]
        np.savez_compressed(target, times=np.array(times), boxes=np.vstack(boxes))
        print(f"{scene['name']}: {len(times)} images, {1000 * (time.time() - start) / len(times):.0f} ms each", flush=True)


if __name__ == "__main__":
    main()
