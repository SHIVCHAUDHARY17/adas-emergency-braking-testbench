"""Makes the training data for the radar network. Writes outputs/radar_<version>.npz.

    python scripts/prepare_radar.py --version v1.0-trainval outputs/*blobs_radar.tgz

Needs scripts/extract_scenes.py with the same version first. Scenes without radar files are left out.
"""
import argparse
import glob

import numpy as np

from brakeguard.config import PROJECT_ROOT
from brakeguard.data.label_tables import read_scenes
from brakeguard.learning.radar_points import VEHICLE, mark_scene, radar_files, read_points, save, useful


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("archives", nargs="+")
    parser.add_argument("--version", default="v1.0-mini", choices=["v1.0-mini", "v1.0-trainval"])
    args = parser.parse_args()
    archives = sorted(f for pattern in args.archives for f in glob.glob(pattern))  # PowerShell does not expand *
    clouds = {t: useful(read_points(raw)) for t, raw in radar_files(archives)}
    print(f"{len(clouds)} radar measurements in {len(archives)} archives")
    done, skipped = [], 0
    for scene in read_scenes(PROJECT_ROOT / "outputs" / f"scenes_{args.version}.npz"):
        try:
            done.append(mark_scene(scene, clouds))
        except KeyError:
            skipped += 1
    if not done:
        raise SystemExit("No scene has all its radar files.")
    save(PROJECT_ROOT / "outputs" / f"radar_{args.version}.npz", done)
    marks = np.concatenate([s.answer for s in done])
    print(f"{len(done)} scenes, {skipped} without radar files, {len(marks):,} points, "
          f"{100 * np.mean(marks == VEHICLE):.1f} % on vehicles")


if __name__ == "__main__":
    main()
