"""What if the camera fails? Real radar without a camera on the 150 validation scenes, with and without
the own network. Writes docs/radar_only.json.

Needs scripts/prepare_radar.py --version v1.0-trainval and scripts/train_radar_net.py first.
The 10 small scenes are measured too, to compare this script with evaluate_radar_net.py. The rules against
false targets were compared with --develop on the training scenes. But the idea to ignore oncoming vehicles
came from looking at the validation scenes.
"""
import argparse
import json
import time
from concurrent.futures import ProcessPoolExecutor

import numpy as np
from nuscenes.utils.splits import train as TRAINING, val as VALIDATION

from brakeguard.bench.radar_driving import Rules, as_target, choose_target, objects_in_path
from brakeguard.bench.replay import replay
from brakeguard.bench.sensor_accuracy import compare, summary
from brakeguard.config import PROJECT_ROOT
from brakeguard.controller import build_library
from brakeguard.data.label_tables import read_scenes
from brakeguard.data.lead_vehicle import lead_track
from brakeguard.learning.radar_points import load

OUTPUTS = PROJECT_ROOT / "outputs"
METHODS = {"radar only": Rules(), "radar + network": Rules(network=True),
           "network, no oncoming": Rules(network=True, ignore_oncoming=True)}   # chosen with --develop
CANDIDATES = METHODS | {
    **{f"network, no oncoming, steady {n}": Rules(network=True, ignore_oncoming=True, steady=n) for n in (2, 3, 4, 6)}}


def one_scene(job: tuple) -> dict:
    points, labels, weights, methods = job
    label = lead_track(labels)
    seen = objects_in_path(points, label.ego_speed, labels.radar_x, weights)
    result = {}
    for name, rules in methods.items():
        gap, closing = choose_target(seen, label.ego_speed, rules)
        result[name] = compare(gap, closing, label), [vars(e) for e in replay(as_target(label, gap, closing)).events]
    km = float(np.sum(label.ego_speed[:-1] * np.diff(label.time)) / 1000)
    return dict(km=km, methods=result)


def measure(scenes: list, labels: dict, weights: np.ndarray, methods: dict) -> dict:
    with ProcessPoolExecutor(2) as pool:
        rows = list(pool.map(one_scene, [(s, labels[s.name], weights, methods) for s in scenes], chunksize=4))
    result = dict(scenes=len(rows), km=sum(r["km"] for r in rows), methods={})
    for name in methods:
        events = [e for r in rows for e in r["methods"][name][1]]
        result["methods"][name] = dict(summary([r["methods"][name][0] for r in rows]),
                                       warnings=sum(e["decision"] == "WARN" for e in events),
                                       brakings=sum(e["decision"] == "BRAKE" for e in events), events=events)
    return result


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--develop", action="store_true", help="compare rules on training scenes, writes docs/radar_only_rules.json")
    args = parser.parse_args()
    start = time.time()
    build_library()
    weights = np.load(OUTPUTS / "radar_net.npy")
    small = {s.name for s in load(OUTPUTS / "radar_v1.0-mini.npz")}
    labels = {s.name: s for s in read_scenes(OUTPUTS / "scenes_v1.0-trainval.npz")}
    scenes = load(OUTPUTS / "radar_v1.0-trainval.npz")
    if args.develop:
        result = {"training": measure([s for s in scenes if s.name in set(TRAINING) - small], labels, weights, CANDIDATES)}
    else:
        result = {"validation": measure([s for s in scenes if s.name in set(VALIDATION)], labels, weights, METHODS),
                  "small": measure([s for s in scenes if s.name in small], labels, weights, METHODS)}
    target = "radar_only_rules.json" if args.develop else "radar_only.json"
    (PROJECT_ROOT / "docs" / target).write_text(json.dumps(result, indent=1), encoding="utf-8")
    for part, r in result.items():
        print(f"{part}: {r['scenes']} scenes, {r['km']:.1f} km")
        for name, m in r["methods"].items():
            print(f"   {name:<34} found {m['found']} of {m['labelled']}, wrong {m['wrong_vehicle']}, nothing {m['nothing']}, "
                  f"extra {m['extra']} of {m['empty']}, {m['warnings']} warnings, {m['brakings']} brakings")
    print(f"{time.time() - start:.0f} s")


if __name__ == "__main__":
    main()
