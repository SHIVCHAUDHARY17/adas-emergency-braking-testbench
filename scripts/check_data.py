"""Day 1 check: is the nuScenes mini data complete, and how well are the sensors aligned in time?

Usage (PowerShell):
    python scripts/check_data.py
"""
import argparse
import sys
from pathlib import Path

import numpy as np
from nuscenes.can_bus.can_bus_api import NuScenesCanBus
from nuscenes.nuscenes import NuScenes
from nuscenes.utils.data_classes import RadarPointCloud

from brakeguard.config import load_data_config
from brakeguard.data.timing import iter_samples

REQUIRED = ["v1.0-mini", "samples", "sweeps", "maps", "can_bus"]


def missing_folders(root: Path) -> list[str]:
    """A folder counts as missing when it does not exist or is empty."""
    return [n for n in REQUIRED if not (root / n).is_dir() or not any((root / n).iterdir())]


def check_scene(nusc: NuScenes, can: NuScenesCanBus, scene: dict) -> dict:
    offsets_ms, kept, total = [], 0, 0
    for sample in iter_samples(nusc, scene):
        cam = nusc.get("sample_data", sample["data"]["CAM_FRONT"])
        radar = nusc.get("sample_data", sample["data"]["RADAR_FRONT"])
        # nuScenes timestamps are in microseconds.
        offsets_ms.append((radar["timestamp"] - cam["timestamp"]) / 1000.0)
        path = str(Path(nusc.dataroot) / radar["filename"])
        kept += RadarPointCloud.from_file(path).nbr_points()
        everything = list(range(18))
        total += RadarPointCloud.from_file(path, everything, everything, everything).nbr_points()

    speeds = [m["vel"][0] for m in can.get_messages(scene["name"], "pose")]
    return {
        "name": scene["name"],
        "samples": len(offsets_ms),
        "offset_mean": float(np.mean(np.abs(offsets_ms))),
        "offset_max": float(np.max(np.abs(offsets_ms))),
        "radar_kept": kept,
        "radar_all": total,
        "speed_max_kmh": max(speeds) * 3.6,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--data", type=Path, help="nuScenes folder (default: configs/data.yaml)")
    root = parser.parse_args().data or load_data_config()[0]

    missing = missing_folders(root)
    if missing:
        print(f"MISSING or empty in {root}: {', '.join(missing)}")
        print("Mini gives: v1.0-mini, samples, sweeps, maps. CAN bus expansion gives: can_bus.")
        return 1

    nusc = NuScenes(version="v1.0-mini", dataroot=str(root), verbose=False)
    can = NuScenesCanBus(dataroot=str(root))

    print("Radar vs camera time offset, front sensors, keyframes only")
    print(f"{'scene':<12}{'samples':>8}{'mean ms':>9}{'max ms':>8}{'radar kept/all':>17}{'max km/h':>10}")
    for scene in nusc.scene:
        r = check_scene(nusc, can, scene)
        points = f"{r['radar_kept']}/{r['radar_all']}"
        print(f"{r['name']:<12}{r['samples']:>8}{r['offset_mean']:>9.1f}{r['offset_max']:>8.1f}"
              f"{points:>17}{r['speed_max_kmh']:>10.1f}")
    print(f"\nOK: {len(nusc.scene)} scenes checked.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
