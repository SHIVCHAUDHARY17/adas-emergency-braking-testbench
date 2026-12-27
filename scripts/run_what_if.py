"""What if the driver stopped reacting? Runs all 850 scenes and writes docs/what_if.json.

    python scripts/run_what_if.py                 about 35 minutes on 4 cores
    python scripts/run_what_if.py --minutes 2     stops earlier; the next call continues
"""
import argparse
import json
import time
from functools import partial

from brakeguard.bench.progress import for_all_scenes
from brakeguard.bench.simulate import load_scenarios
from brakeguard.bench.what_if import run_scene
from brakeguard.config import PROJECT_ROOT
from brakeguard.data.label_tables import PEOPLE_FROM, read_scenes

# name: (file for finished scenes, junction prediction, changes to the car and road, with people)
VERSIONS = {
    "vehicle ahead only": ("ahead", False, {}, False),
    "with crossing prediction": ("crossing", True, {}, False),
    "snow, road unknown": ("snow_unknown", True, {"max_decel": 3.0}, False),
    "snow, road known": ("snow_known", True, {"max_decel": 3.0, "grip_known": True}, False),
    "with people": ("people", True, {}, True),
}


def _one(scene, crossing: bool, changes: dict, people: bool) -> list[tuple]:
    setup = load_scenarios()
    setup["vehicle"] |= changes
    return run_scene(scene, setup, crossing=crossing, people=people)


def kinds_of(outcome, two_wheelers: dict) -> str:
    if outcome.vehicle >= PEOPLE_FROM:
        return "person"
    return "two-wheeler" if outcome.vehicle in two_wheelers[outcome.scene] else "other vehicle"


def summary(pairs: list[tuple], two_wheelers: dict | None = None) -> dict:
    """two_wheelers: numbers per scene. If given, count by what was hit, otherwise by how it moved."""
    kinds = ("person", "two-wheeler", "other vehicle") if two_wheelers else ("ahead", "crossing", "oncoming")
    kind_of = (lambda a: kinds_of(a, two_wheelers)) if two_wheelers else (lambda a: a.kind)
    crashes = [(a, b) for a, b in pairs if a.crash_s is not None and a.front]
    calm = [(a, b) for a, b in pairs if a.crash_s is None]
    result = dict(runs=len(pairs), crashes_without=len(crashes), side_or_back=len(pairs) - len(crashes) - len(calm),
                  situations=len({(a.scene, a.vehicle) for a, _ in crashes}),
                  calm=len(calm), calm_braked=sum(b.braked_s is not None for _, b in calm),
                  calm_warned=sum(b.warned_s is not None for _, b in calm), kinds={})
    for kind in ("all",) + kinds:
        here = [(a, b) for a, b in crashes if kind in ("all", kind_of(a))]
        left = [(a, b) for a, b in here if b.crash_s is not None and b.front]
        result["kinds"][kind] = dict(
            crashes=len(here), situations=len({(a.scene, a.vehicle) for a, _ in here}), avoided=sum(b.crash_s is None for _, b in here), left=len(left),
            other=sum(b.crash_s is not None and not b.front for _, b in here),
            impact_before=sum(a.impact_kmh for a, _ in left) / len(left) if left else None,
            impact_after=sum(b.impact_kmh for _, b in left) / len(left) if left else None)
    return result


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--minutes", type=float, default=1e9)
    args = parser.parse_args()
    outputs, until = PROJECT_ROOT / "outputs", time.time() + args.minutes * 60
    scenes = read_scenes(outputs / "scenes_v1.0-trainval.npz")
    results = {}
    for name, (file, crossing, changes, people) in VERSIONS.items():
        done = for_all_scenes(partial(_one, crossing=crossing, changes=changes, people=people), scenes,
                              outputs / f"what_if_{file}.pkl", until)
        if done is None:
            return
        wheels = {s.name: set(s.two_wheelers.tolist()) for s in scenes} if people else None
        results[name] = summary([pair for pairs in done.values() for pair in pairs], wheels)
    (PROJECT_ROOT / "docs" / "what_if.json").write_text(json.dumps(results, indent=1), encoding="utf-8")
    for name, r in results.items():
        print(f"{name}: {r['runs']} runs, {r['crashes_without']} crashes without the function "
              f"in {r['situations']} situations")
        for kind, k in r["kinds"].items():
            print(f"   {kind:<13} {k['avoided']} of {k['crashes']} avoided, {k['situations']} different situations")
        print(f"   no crash without it: {r['calm']} runs, braked anyway in {r['calm_braked']}, warned in {r['calm_warned']}")


if __name__ == "__main__":
    main()
