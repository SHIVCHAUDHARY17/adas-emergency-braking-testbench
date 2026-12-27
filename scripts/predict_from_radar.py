"""Can the real front radar predict a crash with a crossing vehicle? Writes docs/radar_junction.json.

850 recorded scenes, compared with the prediction from human labels. Nobody crashes in the recordings, so
every braking would be a false one. Needs scripts/prepare_moving.py first. About 2 minutes.
"""
import json
from concurrent.futures import ProcessPoolExecutor

import numpy as np
from nuscenes.utils.splits import train as TRAINING, val as VALIDATION

from brakeguard.bench.radar_junction import Trust, compare_scene
from brakeguard.config import PROJECT_ROOT
from brakeguard.controller import build_library
from brakeguard.data.label_tables import read_scenes


def one_scene(job: tuple):
    scene, count, points = job
    return compare_scene(scene, np.split(points.astype(float), np.cumsum(count)[:-1]), Trust())


def main() -> None:
    build_library()
    scenes = {s.name: s for s in read_scenes(PROJECT_ROOT / "outputs" / "scenes_v1.0-trainval.npz")}
    result = {}
    with np.load(PROJECT_ROOT / "outputs" / "radar_moving.npz") as data, ProcessPoolExecutor(2) as pool:
        for part, names in (("training", sorted(TRAINING)), ("validation", sorted(VALIDATION))):
            jobs = [(scenes[n], data["count_" + n], data["points_" + n]) for n in names]
            rows = list(pool.map(one_scene, jobs, chunksize=8))
            dangerous = [v for r in rows for v in r.dangerous.values()]
            later = sorted(radar - label for label, radar in dangerous if radar is not None)
            result[part] = dict(scenes=len(rows), km=sum(r.km for r in rows), dangerous=len(dangerous), predicted=len(later),
                                later_s=[round(v, 2) for v in later], warnings=sum(r.warnings for r in rows),
                                brakings=sum(r.brakings for r in rows), objects_without_vehicle=sum(r.alarms for r in rows))
            r = result[part]
            print(f"{part}: {r['scenes']} scenes, {r['km']:.1f} km. {r['predicted']} of {r['dangerous']} dangerous crossing vehicles "
                  f"predicted, {np.median(later) if later else 0:.2f} s later than from the labels (median). "
                  f"{r['warnings']} warnings, {r['brakings']} false brakings")
    (PROJECT_ROOT / "docs" / "radar_junction.json").write_text(json.dumps(result, indent=1), encoding="utf-8")


if __name__ == "__main__":
    main()
