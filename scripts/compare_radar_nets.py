"""Is a larger radar network better, and what does it cost? Writes docs/radar_net_sizes.json.

The choice is made only with training scenes: some for the training, others for the comparison. The
validation scenes of train_radar_net.py stay untouched, otherwise their result would look too good.
Every shape uses the same scenes. About 40 minutes; finished shapes are kept.
"""
import argparse
import json
import time

import numpy as np
from nuscenes.utils.splits import train as TRAIN_SCENES

from brakeguard.config import PROJECT_ROOT
from brakeguard.learning.radar_net import Shape
from brakeguard.learning.radar_points import UNSURE, VEHICLE, load
from brakeguard.learning.training import MOVING_KINDS, average_precision, scene_scores, train

SHAPES = {
    "smaller": Shape(hidden=16),
    "as now": Shape(),
    "larger": Shape(hidden=64),
    "much larger": Shape(hidden=128),
    "longer memory": Shape(sweeps=8, neighbours=48),
    "wider view": Shape(radius_m=4.0, neighbours=48),
    "wider and longer": Shape(radius_m=4.0, sweeps=8, neighbours=96),
}


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--only", nargs="+", default=list(SHAPES), choices=list(SHAPES))
    args = parser.parse_args()
    target = PROJECT_ROOT / "docs" / "radar_net_sizes.json"
    result = json.loads(target.read_text(encoding="utf-8")) if target.exists() else {}
    small = {s.name for s in load(PROJECT_ROOT / "outputs" / "radar_v1.0-mini.npz")}
    allowed = set(TRAIN_SCENES) - small
    scenes = [s for s in load(PROJECT_ROOT / "outputs" / "radar_v1.0-trainval.npz") if s.name in allowed]
    # Scenes that follow each other were often recorded on the same trip. So the comparison part is one block at the end.
    training, compared = scenes[:560:2], scenes[600::2]
    points, answer = (np.concatenate([getattr(s, k) for s in compared]) for k in ("points", "answer"))
    sure = answer != UNSURE
    standing = sure & ~np.isin(points[:, 5], MOVING_KINDS)
    for name in args.only:
        if name in result:
            continue
        shape, start = SHAPES[name], time.time()
        weights = train(training, epochs=8, every=3, at_once=8, shape=shape).flat_weights()
        score = np.concatenate([scene_scores(s, weights, shape) for s in compared])
        result[name] = dict(vars(shape), weights=shape.weights, sums_per_neighbour=shape.sums_per_neighbour,
                            training_scenes=len(training), compared_scenes=len(compared),
                            all=average_precision(score[sure], answer[sure] == VEHICLE),
                            standing=average_precision(score[standing], answer[standing] == VEHICLE))
        target.write_text(json.dumps(result, indent=1), encoding="utf-8")
        r = result[name]
        print(f"{name:<17} {r['weights']:>6} weights: all {r['all']:.3f}, standing {r['standing']:.3f}, {time.time() - start:.0f} s", flush=True)


if __name__ == "__main__":
    main()
