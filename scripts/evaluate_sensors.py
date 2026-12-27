"""Real radar and camera on the 10 mini scenes, compared with the labels. Writes docs/sensor_results.json.

Needs v1.0-mini, can_bus, scripts/extract_scenes.py and scripts/detect_vehicles.py first.
"""
import json

import numpy as np
from nuscenes.nuscenes import NuScenes

from brakeguard.bench.sensor_accuracy import evaluate_sensors
from brakeguard.config import PROJECT_ROOT, load_data_config


def main() -> None:
    root, version = load_data_config()
    nusc = NuScenes(version=version, dataroot=str(root), verbose=False)
    outputs = PROJECT_ROOT / "outputs"
    result, runs = evaluate_sensors(nusc, root, outputs)
    (PROJECT_ROOT / "docs" / "sensor_results.json").write_text(json.dumps(result, indent=1), encoding="utf-8")
    for run in runs:
        np.savez_compressed(outputs / f"run_{run.name}.npz", **{k: v for k, v in vars(run).items() if k != "name" and v is not None})
    print(f"{result['measurements']} radar measurements, own speed error {result['own_speed_error_ms']:.2f} m/s")
    for name, m in result["methods"].items():
        closing = "" if m["closing_error_ms"] is None else f", speed error {m['closing_error_ms']:.2f} m/s"
        print(f"{name:<15} found {m['found_percent']:.0f} %, extra {m['extra_percent']:.0f} %, "
              f"distance error {m['gap_error_m']:.2f} m{closing}")
    for name, events in result["events"].items():
        print(f"{name:<15} {sum(e['decision'] == 'WARN' for e in events)} warnings, "
              f"{sum(e['decision'] == 'BRAKE' for e in events)} brakings")


if __name__ == "__main__":
    main()
