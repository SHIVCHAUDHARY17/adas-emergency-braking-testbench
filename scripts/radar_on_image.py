"""Draws radar points on camera images and compares our pixels with the nuScenes toolkit.

Needs the sensor files (v1.0-mini). Images are saved in outputs/.
"""
import cv2
import numpy as np
from nuscenes.nuscenes import NuScenes, NuScenesExplorer

from brakeguard.config import PROJECT_ROOT, load_data_config
from brakeguard.perception.radar_projection import project_sample


def main() -> None:
    root, version = load_data_config()
    nusc = NuScenes(version=version, dataroot=str(root), verbose=False)
    toolkit = NuScenesExplorer(nusc)
    out = PROJECT_ROOT / "outputs"
    out.mkdir(exist_ok=True)
    largest = 0.0
    for scene in nusc.scene:
        sample = nusc.get("sample", scene["first_sample_token"])
        for _ in range(scene["nbr_samples"] // 2):  # one image from the middle of each scene
            sample = nusc.get("sample", sample["next"])
        pixels, depth, visible = project_sample(nusc, sample)
        theirs = toolkit.map_pointcloud_to_image(sample["data"]["RADAR_FRONT"], sample["data"]["CAM_FRONT"])[0]
        if visible.sum() != theirs.shape[1]:
            print(f"{scene['name']}: different number of points, ours {visible.sum()}, toolkit {theirs.shape[1]}")
        elif visible.any():
            largest = max(largest, float(np.abs(pixels[:, visible] - theirs[:2]).max()))
        image = cv2.imread(nusc.get_sample_data_path(sample["data"]["CAM_FRONT"]))
        for (u, v), d in zip(pixels[:, visible].T, depth[visible]):
            near = float(np.clip(1 - d / 80, 0, 1))
            cv2.circle(image, (int(u), int(v)), 8, (int(255 * (1 - near)), 90, int(255 * near)), -1)
        cv2.imwrite(str(out / f"radar_{scene['name']}.jpg"), image)
    print(f"Largest pixel difference to the toolkit: {largest:.4f}")


if __name__ == "__main__":
    main()
