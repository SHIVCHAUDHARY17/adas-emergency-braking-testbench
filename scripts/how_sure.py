"""How sure are the main results? Writes docs/how_sure.json. Needs the saved runs of run_what_if.py and train_radar_net.py.

    python scripts/how_sure.py     about 5 minutes
"""
import json
import pickle

import numpy as np
from nuscenes.utils.splits import val as TEST_SCENES

from brakeguard.bench.certainty import DrawnPrecision, draw_again, middle_range, rare_events, share
from brakeguard.config import PROJECT_ROOT
from brakeguard.learning.radar_points import UNSURE, VEHICLE, load
from brakeguard.learning.training import scene_scores, simple_rule

OUTPUTS, DOCS = PROJECT_ROOT / "outputs", PROJECT_ROOT / "docs"


def read(name: str):
    return json.loads((DOCS / f"{name}.json").read_text(encoding="utf-8"))


def crashes_per_scene(file: str, kind: str | None = None) -> dict[str, tuple[int, int]]:
    """scene: (crashes without the function, prevented). Only scenes with crashes."""
    counts = {}
    for name, pairs in pickle.loads((OUTPUTS / f"what_if_{file}.pkl").read_bytes())["done"].items():
        real = [(a, b) for a, b in pairs if a.crash_s is not None and a.front and kind in (None, a.kind)]
        if real:
            counts[name] = len(real), sum(b.crash_s is None for _, b in real)
    return counts


def prevented() -> dict:
    result = {}
    for kind in ("all", "ahead", "crossing"):
        now, first = (crashes_per_scene(f, None if kind == "all" else kind) for f in ("crossing", "ahead"))
        assert now.keys() == first.keys(), "the two versions were not tested with the same runs"
        crashes = np.array([now[s][0] for s in now])
        good, before = np.array([now[s][1] for s in now]), np.array([first[s][1] for s in now])
        hits, tries = int(good.sum()), int(crashes.sum())
        # A draw can miss all scenes with many crashes, but never all scenes.
        result[kind] = dict(
            crashes=tries, prevented=hits, scenes=len(now), all_prevented_scenes=int((good == crashes).sum()),
            range=middle_range(draw_again(len(now), lambda n: (n * good).sum() / (n * crashes).sum())),
            range_if_independent=share(hits, tries),
            better_than_without_prediction=middle_range(draw_again(len(now), lambda n: (n * (good - before)).sum() / (n * crashes).sum())))
    return result


def network() -> dict:
    scenes = [s for s in load(OUTPUTS / "radar_v1.0-trainval.npz") if s.name in set(TEST_SCENES)]
    weights = np.load(OUTPUTS / "radar_net.npy")
    score, rule, answer, number = (np.concatenate(p) for p in zip(*(
        (scene_scores(s, weights), simple_rule(s.points), s.answer, np.full(len(s.points), i)) for i, s in enumerate(scenes))))
    sure = answer != UNSURE
    both = [DrawnPrecision(x[sure], answer[sure] == VEHICLE, number[sure]) for x in (score, rule)]
    once = np.ones(len(scenes), int)
    draws = draw_again(len(scenes), lambda n: np.array([b(n) for b in both]), times=1000)
    return dict(scenes=len(scenes), network=both[0](once), rule=both[1](once), network_range=middle_range(draws[:, 0]),
                rule_range=middle_range(draws[:, 1]), difference_range=middle_range(draws[:, 0] - draws[:, 1]))


def false_brakings() -> dict:
    real, radar = read("results")["real"]["all"], read("radar_only")["validation"]
    cases = {"labels": (real["brakings"], real["km"]),
             "radar and network, no camera": (radar["methods"]["network, no oncoming"]["brakings"], radar["km"])}
    return {name: dict(brakings=n, km=km, per_100_km=[100 * v / km for v in rare_events(n)]) for name, (n, km) in cases.items()}


def main() -> None:
    cross = list(read("radar_junction").values())
    seen, all_of_them = sum(r["predicted"] for r in cross), sum(r["dangerous"] for r in cross)
    result = dict(prevented=prevented(), network=network(), false_brakings=false_brakings(),
                  junction_with_radar=dict(predicted=seen, dangerous=all_of_them, range=share(seen, all_of_them)))
    (DOCS / "how_sure.json").write_text(json.dumps(result, indent=1), encoding="utf-8")
    print(json.dumps(result, indent=1))


if __name__ == "__main__":
    main()
