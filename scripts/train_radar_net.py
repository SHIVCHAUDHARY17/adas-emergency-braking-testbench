"""Trains the radar network. Needs PyTorch: pip install -r requirements-training.txt

    python scripts/train_radar_net.py --trial    10 small scenes, each one tested with a network that never saw it
    python scripts/train_radar_net.py            all scenes with the official split, needs the large radar files
"""
import argparse
import json
import time

import numpy as np
from nuscenes.utils.splits import train as TRAIN_SCENES, val as TEST_SCENES

from brakeguard.config import PROJECT_ROOT
from brakeguard.learning.radar_points import UNSURE, VEHICLE, load
from brakeguard.learning.training import measure, scene_scores, small_version, train

OUTPUTS, DOCS = PROJECT_ROOT / "outputs", PROJECT_ROOT / "docs"


def compare(scenes: list, scores: list, small: list) -> dict:
    points, answer = np.concatenate([s.points for s in scenes]), np.concatenate([s.answer for s in scenes])
    sure = answer != UNSURE
    return measure(points[sure], np.concatenate(scores)[sure], np.concatenate(small)[sure], answer[sure] == VEHICLE)


def show(result: dict) -> None:
    for name, r in result.items():
        print(f"{name:<9} {r['points']:>9,} points: network {r['network']:.3f}, with 8 bits {r['network_8bit']:.3f} "
              f"({100 * r['same_answer']:.1f} % same answers), simple rule {r['simple_rule']:.3f}, "
              f"guessing {r['guessing']:.3f}. Finds {100 * r['found']:.0f} %, {100 * r['correct']:.0f} % of its finds are right")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--trial", action="store_true")
    parser.add_argument("--epochs", type=int, default=12)
    args = parser.parse_args()
    start = time.time()
    small = load(OUTPUTS / "radar_v1.0-mini.npz")
    if args.trial:
        scores, scores8 = [], []
        for test in small:
            others = [s for s in small if s.name != test.name]
            weights = train(others, args.epochs).flat_weights()
            weights8 = small_version(weights, others)
            np.save(OUTPUTS / f"radar_net_without_{test.name}.npy", weights)
            (OUTPUTS / f"radar_net_without_{test.name}.bin").write_bytes(weights8)
            scores.append(scene_scores(test, weights))
            scores8.append(scene_scores(test, weights8))
            print(f"{test.name} tested, {time.time() - start:.0f} s")
        result = dict(kind="trial with 10 scenes, each tested with a network trained on the other 9",
                      weights=len(weights), bytes_8bit=len(weights8), scenes=len(small), result=compare(small, scores, scores8),
                      per_scene={s.name: compare([s], [p], [q])["all"] for s, p, q in zip(small, scores, scores8)})
        (DOCS / "radar_net_trial.json").write_text(json.dumps(result, indent=1), encoding="utf-8")
        show(result["result"])
        return

    scenes = load(OUTPUTS / "radar_v1.0-trainval.npz")
    # The 10 small scenes stay out of the training, because the whole function is measured on them.
    keep_out = {s.name for s in small}
    training = [s for s in scenes if s.name in set(TRAIN_SCENES) - keep_out]
    testing = [s for s in scenes if s.name in set(TEST_SCENES)]
    model = train(training, args.epochs, every=3, report=lambda text: print(text, f"{time.time() - start:.0f} s", flush=True))
    weights = model.flat_weights()
    weights8 = small_version(weights, training)
    np.save(OUTPUTS / "radar_net.npy", weights)
    (OUTPUTS / "radar_net.bin").write_bytes(weights8)
    result = dict(kind="official split", weights=len(weights), bytes_8bit=len(weights8), training_scenes=len(training),
                  scenes=len(testing), result=compare(testing, *([scene_scores(s, w) for s in testing] for w in (weights, weights8))))
    (DOCS / "radar_net.json").write_text(json.dumps(result, indent=1), encoding="utf-8")
    show(result["result"])


if __name__ == "__main__":
    main()
