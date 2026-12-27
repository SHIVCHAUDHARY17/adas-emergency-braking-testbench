"""An idea that was not adopted: follow other cars along their curve, and check oncoming cars too.

It should help when somebody turns left in front of the other. The rule was chosen with the training scenes only
and then tested once with the validation scenes. There it prevented nothing more, but it warned and braked more often.
"""
import numpy as np

from brakeguard.bench.replay import replay
from brakeguard.bench.what_if import Road, simulate
from brakeguard.data.label_tables import SceneLabels
from brakeguard.data.lead_vehicle import lead_track
from brakeguard.data.traffic import Traffic, with_crossing

COUNTS = ("crashes", "prevented", "oncoming", "oncoming_prevented", "calm", "calm_braked", "calm_warned", "false_brakings", "warnings")


def one_scene(job: tuple[SceneLabels, list, dict]) -> dict[str, dict[str, int]]:
    """job: scene, its runs without the function, setup. Returns the counts without and with the idea."""
    scene, runs, setup = job
    road, base, result = Road(scene.ego), lead_track(scene), {}
    for name, follow in (("now", False), ("follow turns", True)):
        traffic, n = Traffic(scene, follow_turns=follow), dict.fromkeys(COUNTS, 0)
        for run in runs:
            again = simulate(scene.name, road, traffic, run.start_s, setup)
            if run.crash_s is None:
                n["calm"] += 1
                n["calm_braked"] += again.braked_s is not None
                n["calm_warned"] += again.warned_s is not None
            elif run.front:
                saved, oncoming = again.crash_s is None, run.kind == "oncoming"
                n["crashes"] += 1
                n["prevented"] += saved
                n["oncoming"] += oncoming
                n["oncoming_prevented"] += oncoming and saved
        drive = replay(with_crossing(base, scene, follow))
        n["false_brakings"], n["warnings"] = drive.count("BRAKE"), drive.count("WARN")
        result[name] = n
    return result


def add_up(rows: list[dict]) -> dict:
    """Sum over the scenes, and how many scenes are better or worse with the idea."""
    total = {name: {c: int(sum(r[name][c] for r in rows)) for c in COUNTS} for name in ("now", "follow turns")}
    change = np.array([r["follow turns"]["prevented"] - r["now"]["prevented"] for r in rows])
    return dict(total, scenes=len(rows), scenes_better=int((change > 0).sum()), scenes_worse=int((change < 0).sum()))
