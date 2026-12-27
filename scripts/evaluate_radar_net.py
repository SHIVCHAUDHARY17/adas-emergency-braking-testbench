"""Does the radar network help the whole function? Needs the same files as scripts/evaluate_sensors.py.

Each of the 10 scenes is measured with a network that never saw it:
    python scripts/evaluate_radar_net.py --trial    networks from  train_radar_net.py --trial
    python scripts/evaluate_radar_net.py            network from   train_radar_net.py
"""
import argparse
import json

import numpy as np
from nuscenes.nuscenes import NuScenes

from brakeguard.bench.replay import replay
from brakeguard.bench.sensor_accuracy import as_track, compare, summary
from brakeguard.config import PROJECT_ROOT, load_data_config
from brakeguard.data.label_tables import read_scenes
from brakeguard.data.lead_vehicle import lead_track
from brakeguard.data.vehicle_signals import load_signals
from brakeguard.learning.radar_net import RadarNet
from brakeguard.perception.fusion import run_scene

METHODS = {"radar only": "radar", "radar + camera": "fused", "radar + network": "net",
           "radar + camera or network": "either", "radar + network with 8 bits": "net8"}


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--trial", action="store_true")
    args = parser.parse_args()
    root, version = load_data_config()
    nusc = NuScenes(version=version, dataroot=str(root), verbose=False)
    outputs, target = PROJECT_ROOT / "outputs", PROJECT_ROOT / "docs" / f"radar_net{'_trial' * args.trial}.json"
    labels = {s.name: lead_track(s) for s in read_scenes(outputs / "scenes_v1.0-mini.npz")}
    parts, events = {m: [] for m in METHODS}, {m: [] for m in METHODS}
    for scene in nusc.scene:
        name = scene["name"]
        file = outputs / (f"radar_net_without_{name}" if args.trial else "radar_net")
        run, run8 = (run_scene(nusc, scene, load_signals(root, name), outputs / f"boxes_{name}.npz", RadarNet(weights))
                     for weights in (np.load(file.with_suffix(".npy")), file.with_suffix(".bin").read_bytes()))
        for method, field in METHODS.items():
            source, field = (run8, "net") if field == "net8" else (run, field)
            gap, closing = getattr(source, f"{field}_gap"), getattr(source, f"{field}_closing")
            parts[method].append(compare(gap, closing, labels[name]))
            events[method] += [e.decision for e in replay(as_track(run, gap, closing)).events]
    saved = json.loads(target.read_text(encoding="utf-8"))
    saved["whole_function"] = {m: dict(summary(p), warnings=sum(str(e) == "WARN" for e in events[m]),
                                       brakings=sum(str(e) == "BRAKE" for e in events[m])) for m, p in parts.items()}
    target.write_text(json.dumps(saved, indent=1), encoding="utf-8")
    for m, r in saved["whole_function"].items():
        print(f"{m:<26} found {r['found']} of {r['labelled']}, wrong {r['wrong_vehicle']}, nothing {r['nothing']}, "
              f"extra {r['extra']} of {r['empty']}, {r['warnings']} warnings, {r['brakings']} brakings")


if __name__ == "__main__":
    main()
