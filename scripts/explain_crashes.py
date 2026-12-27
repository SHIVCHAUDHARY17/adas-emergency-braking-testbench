"""Why are some what-if crashes still not prevented? Writes docs/remaining.json. Needs the saved runs of run_what_if.py.

    python scripts/explain_crashes.py     a few seconds
"""
import json
import pickle

import numpy as np

from brakeguard.bench.certainty import draw_again, middle_range
from brakeguard.bench.remaining import REASONS, is_brush, metres_after_recording, reason
from brakeguard.bench.what_if import Road
from brakeguard.config import PROJECT_ROOT
from brakeguard.data.label_tables import read_scenes
from brakeguard.data.traffic import Traffic


def road_part(metres: float) -> str:
    return "recorded" if metres == 0 else "up to 10 m after" if metres <= 10 else "further"


def summary(per_scene: dict[str, list[int]]) -> dict:
    """per_scene: crashes and prevented crashes of every scene."""
    crashes, prevented = np.array(list(per_scene.values())).T
    return dict(crashes=int(crashes.sum()), prevented=int(prevented.sum()), scenes=len(per_scene),
                range=middle_range(draw_again(len(per_scene), lambda n: (n * prevented).sum() / (n * crashes).sum())))


def main() -> None:
    outputs = PROJECT_ROOT / "outputs"
    done = pickle.loads((outputs / "what_if_crossing.pkl").read_bytes())["done"]
    counts = {r: dict(ahead=0, crossing=0, oncoming=0, scenes=set()) for r in REASONS}
    parts, crossing_recorded = {}, [0, 0]
    brushes = prevented_brushes = already_standing = 0
    for scene in read_scenes(outputs / "scenes_v1.0-trainval.npz"):
        crashes = [(a, b) for a, b in done[scene.name] if a.crash_s is not None and a.front]
        if not crashes:
            continue
        road, traffic = Road(scene.ego), Traffic(scene)
        for without, with_function in crashes:
            brush = is_brush(road, traffic, without)
            if brush and without.kind != "oncoming":
                brushes += 1
                prevented_brushes += with_function.crash_s is None
            part = road_part(metres_after_recording(road, traffic, without))
            here = parts.setdefault(part, {}).setdefault(scene.name, [0, 0])
            for count in (here, crossing_recorded) if (part, without.kind) == ("recorded", "crossing") else (here,):
                count[0] += 1
                count[1] += with_function.crash_s is None
            if with_function.crash_s is not None:
                why = counts[reason(without, with_function, brush)]
                why[without.kind] += 1
                why["scenes"].add(scene.name)
                already_standing += not with_function.front
    result = dict(reasons={r: dict(c, scenes=len(c["scenes"])) for r, c in counts.items()}, brushes=brushes,
                  prevented_brushes=prevented_brushes, already_standing=already_standing,
                  road={p: summary(s) for p, s in parts.items()}, crossing_on_recorded_road=crossing_recorded)
    (PROJECT_ROOT / "docs" / "remaining.json").write_text(json.dumps(result, indent=1), encoding="utf-8")
    for r, c in result["reasons"].items():
        print(f"{REASONS[r]:<62} ahead {c['ahead']:>2}, crossing {c['crossing']:>2}, oncoming {c['oncoming']:>2}, scenes {c['scenes']}")
    for part, r in result["road"].items():
        print(f"Road {part:<17} {r['prevented']} of {r['crashes']} prevented, {r['scenes']} scenes, range {r['range'][0]:.2f} to {r['range'][1]:.2f}")
    print(f"Crossing on recorded road: {crossing_recorded[1]} of {crossing_recorded[0]}")
    print(f"{brushes} brushes in all, {prevented_brushes} prevented. In {already_standing} remaining crashes the other vehicle hits our side or back.")


if __name__ == "__main__":
    main()
