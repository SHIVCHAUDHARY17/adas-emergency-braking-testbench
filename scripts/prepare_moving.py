"""Keeps only the moving points of the real front radar, for predict_from_radar.py. Writes outputs/radar_moving.npz.

    python scripts/prepare_moving.py outputs/*blobs_radar.tgz

Needs scripts/extract_scenes.py --version v1.0-trainval first. About 1 minute.
"""
import argparse
import glob

import numpy as np

from brakeguard.config import PROJECT_ROOT
from brakeguard.data.label_tables import read_scenes
from brakeguard.learning.radar_points import radar_files, read_points
from brakeguard.tracking.moving_objects import MOVING

AHEAD_M, ASIDE_M = 80.0, 60.0


def moving_points(points: np.ndarray) -> np.ndarray:
    """(N, 6) as in radar_points.COLUMNS to (M, 4): forward, left, speed over ground as a vector."""
    p = points[:, [0, 1, 3, 4]]
    return p[(p[:, 0] > 0) & (p[:, 0] < AHEAD_M) & (np.abs(p[:, 1]) < ASIDE_M) & (np.hypot(p[:, 2], p[:, 3]) > MOVING)]


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("archives", nargs="+")
    archives = sorted(f for pattern in parser.parse_args().archives for f in glob.glob(pattern))
    clouds = {t: moving_points(read_points(raw)) for t, raw in radar_files(archives)}
    data = {}
    for scene in read_scenes(PROJECT_ROOT / "outputs" / "scenes_v1.0-trainval.npz"):
        mine = [clouds[t] for t in np.round(scene.ego[:, 0] * 1e6).astype(np.int64).tolist()]
        data["count_" + scene.name] = np.array([len(c) for c in mine])
        data["points_" + scene.name] = np.concatenate(mine)
    np.savez_compressed(PROJECT_ROOT / "outputs" / "radar_moving.npz", **data)
    print(f"{len(data) // 2} scenes, {sum(len(v) for k, v in data.items() if k.startswith('points_')):,} moving points")


if __name__ == "__main__":
    main()
