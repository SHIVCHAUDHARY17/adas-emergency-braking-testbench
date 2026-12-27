"""Would the real radars see crossing vehicles? Writes docs/side_radars.json.

    python scripts/look_sideways.py outputs/*blobs_radar.tgz

Needs scripts/extract_scenes.py --version v1.0-trainval and scripts/extract_mounts.py first. About 10 minutes.
"""
import argparse
import glob
import json
import re
import tarfile
import time
from collections import defaultdict

import numpy as np

from brakeguard.bench.side_radars import CHANNELS, look, shares
from brakeguard.config import PROJECT_ROOT
from brakeguard.data.label_tables import read_scenes
from brakeguard.learning.radar_points import read_points

FILE_NAME = re.compile(r"/([^/]+)__(RADAR_FRONT(?:_LEFT|_RIGHT)?)__(\d+)\.pcd$")


def read_archive(path: str) -> dict:
    """(car and trip, radar) -> sorted list of (time in microseconds, points)."""
    clouds = defaultdict(list)
    with tarfile.open(path, "r|gz") as tar:
        for member in tar:
            name = FILE_NAME.search(member.name)
            if name:
                points = read_points(tar.extractfile(member).read())[:, :2]
                clouds[name.group(1), name.group(2)].append((int(name.group(3)), points))
    return {k: sorted(v, key=lambda m: m[0]) for k, v in clouds.items()}


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("archives", nargs="+")
    args = parser.parse_args()
    outputs, start = PROJECT_ROOT / "outputs", time.time()
    mounts = json.loads((outputs / "radar_mounts.json").read_text(encoding="utf-8"))
    scenes = read_scenes(outputs / "scenes_v1.0-trainval.npz")
    trip_of = {}
    parts, done = [], set()
    for archive in sorted(f for pattern in args.archives for f in glob.glob(pattern)):
        clouds = read_archive(archive)
        trip_of = {t: trip for (trip, channel), rows in clouds.items() if channel == "RADAR_FRONT" for t, _ in rows}
        for scene in scenes:
            times = np.round(scene.ego[:, 0] * 1e6).astype(np.int64)
            trip = trip_of.get(int(times[0]))
            if trip is None or scene.name in done:
                continue
            mine = {c: [(t / 1e6, p) for t, p in clouds.get((trip, c), []) if times[0] - 50_000 <= t <= times[-1] + 50_000]
                    for c in CHANNELS}
            if len(mine["RADAR_FRONT"]) != len(times):
                raise ValueError(f"{scene.name}: {len(mine['RADAR_FRONT'])} radar files for {len(times)} measurements")
            parts.append(look(scene, mine, mounts[scene.name]))
            done.add(scene.name)
        print(f"{len(done)} scenes, {time.time() - start:.0f} s", flush=True)
    result = dict(scenes=len(done), parts=shares(parts))
    (PROJECT_ROOT / "docs" / "side_radars.json").write_text(json.dumps(result, indent=1), encoding="utf-8")
    for name, r in result["parts"].items():
        if r["moments"]:
            print(f"{name:<18} {r['moments']:>7} moments, {r['vehicles']:>5} vehicles: front {100 * r['front']:.0f} %, "
                  f"side {100 * r['side']:.0f} %, together {100 * r['together']:.0f} %")


if __name__ == "__main__":
    main()
