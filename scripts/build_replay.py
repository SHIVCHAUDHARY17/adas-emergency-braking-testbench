"""Builds outputs/replay.html: some what-if runs from above, with and without the function.

The page contains positions from nuScenes, so it stays in outputs/ and is never committed.
Needs outputs/scenes_v1.0-trainval.npz (scripts/extract_scenes.py).
"""
import json

from brakeguard.bench.replay_export import export
from brakeguard.bench.simulate import load_scenarios
from brakeguard.config import PROJECT_ROOT
from brakeguard.data.label_tables import read_scenes

# Scene, start, people too?, name on the page, what to look at. Two of them are failures, on purpose.
RUNS = [
    ("scene-0629", 2.5, False, "Car from the side", "The other car is not in front of us yet. The function looks 2.5 seconds ahead and sees where both would meet."),
    ("scene-1079", 4.5, False, "Vehicle ahead", "The driver does not react to a vehicle ahead that is almost standing."),
    None,
    ("scene-0044", 0.5, False, "Too late", "The other car is predicted late. The function brakes, but only the last moment is left. This one is not solved."),
    ("scene-0695", 5.5, False, "Oncoming car", "Oncoming cars are ignored, because braking for them would cause false alarms. This one is not solved."),
]
PERSON = ("Person on the road", "People are predicted in any walking direction, even if they walk slowly.")


def find_person(scenes, setup) -> tuple:
    """The prevented crash with a person that would have been the fastest, from the saved what-if runs."""
    import pickle
    done = pickle.loads((PROJECT_ROOT / "outputs" / "what_if_people.pkl").read_bytes())["done"]
    cases = [(a.impact_kmh, a.scene, a.start_s) for rows in done.values() for a, b in rows
             if a.crash_s and a.crash_s > 2.5 and a.vehicle >= 1_000_000 and a.front and b.crash_s is None]
    _, scene, start = max(cases)
    return scene, start, True, *PERSON


def main() -> None:
    setup = load_scenarios()
    scenes = {s.name: s for s in read_scenes(PROJECT_ROOT / "outputs" / "scenes_v1.0-trainval.npz")}
    runs = []
    for run in RUNS:
        name, start, people, title, text = run or find_person(scenes, setup)
        runs.append(dict(name=title, text=text) | export(scenes[name], start, setup, people))
        a, b = runs[-1]["without"], runs[-1]["with_it"]
        print(f"{title:<20} {name} from {start} s: without {a['impact']} km/h, with "
              f"{'no crash' if b['crash'] is None else str(b['impact']) + ' km/h'}, {len(runs[-1]['others'])} others")
    page = (PROJECT_ROOT / "web" / "replay.html").read_text(encoding="utf-8")
    page = page.replace("/*DATA*/", "const RUNS = " + json.dumps(runs, separators=(",", ":")).replace("NaN", "null") + ";")
    (PROJECT_ROOT / "outputs" / "replay.html").write_text(page, encoding="utf-8")
    print(f"outputs/replay.html, {len(page) // 1024} KB")


if __name__ == "__main__":
    main()
