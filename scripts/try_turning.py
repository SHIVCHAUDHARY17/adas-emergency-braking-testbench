"""Would it help to follow turning cars along their curve? Writes docs/turning.json. Needs the saved runs of run_what_if.py.

    python scripts/try_turning.py     about 20 minutes
"""
import json
import pickle
from concurrent.futures import ProcessPoolExecutor

from nuscenes.utils.splits import val

from brakeguard.bench.simulate import load_scenarios
from brakeguard.bench.turning import add_up, one_scene
from brakeguard.config import PROJECT_ROOT
from brakeguard.data.label_tables import read_scenes


def main() -> None:
    outputs, setup = PROJECT_ROOT / "outputs", load_scenarios()
    done = pickle.loads((outputs / "what_if_crossing.pkl").read_bytes())["done"]
    scenes = read_scenes(outputs / "scenes_v1.0-trainval.npz")
    with ProcessPoolExecutor(4) as pool:
        rows = list(pool.map(one_scene, [(s, [a for a, _ in done[s.name]], setup) for s in scenes], chunksize=8))
    result = {part: add_up([r for s, r in zip(scenes, rows) if (s.name in set(val)) == (part == "validation")])
              for part in ("training", "validation")}
    (PROJECT_ROOT / "docs" / "turning.json").write_text(json.dumps(result, indent=1), encoding="utf-8")
    print(json.dumps(result, indent=1))


if __name__ == "__main__":
    main()
