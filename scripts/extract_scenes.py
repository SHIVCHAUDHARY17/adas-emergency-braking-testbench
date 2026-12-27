"""Reads the big label tables once and saves a small file in outputs/. Takes a few minutes for 850 scenes."""
import argparse
import time

from brakeguard.config import PROJECT_ROOT, load_data_config
from brakeguard.data.label_tables import load_scenes, save_scenes


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--version", default="v1.0-mini", choices=["v1.0-mini", "v1.0-trainval"])
    args = parser.parse_args()
    root, _ = load_data_config()
    start = time.time()
    scenes = load_scenes(root / args.version)
    target = PROJECT_ROOT / "outputs" / f"scenes_{args.version}.npz"
    save_scenes(target, scenes)
    print(f"{len(scenes)} scenes in {time.time() - start:.0f} s -> {target.name}")


if __name__ == "__main__":
    main()
