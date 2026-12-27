"""Runs the controller over many real scenes and counts what it would have done."""
from dataclasses import asdict
from functools import partial
from pathlib import Path

from nuscenes.utils.splits import val

from brakeguard.bench.progress import for_all_scenes
from brakeguard.bench.replay import frames_of, lowest_ttc, replay
from brakeguard.can_io.codec import decode
from brakeguard.controller import load_limits
from brakeguard.data.label_tables import SceneLabels, read_scenes
from brakeguard.data.lead_vehicle import lead_track
from brakeguard.data.traffic import track_with_people, with_crossing

VALIDATION = set(val)


def _one_scene(scene: SceneLabels, thresholds: list[float], grips: list[float]) -> dict:
    track = with_crossing(lead_track(scene), scene)
    frames = frames_of(track)
    result = replay(track, frames=frames)
    # All messages are correct here, so every fault report after the start is wrong.
    false_fault = any(decode(f)["Faults"] for t, f in result.status[::10] if t >= 500)
    sweep = {}
    for threshold in thresholds:
        r = replay(track, load_limits(brake_threshold=threshold), frames)
        sweep[threshold] = (r.count("WARN"), r.count("BRAKE"))
    # What if the road value is wrong and claims a slippery road, while the road is dry?
    wrong_grip = {}
    for grip in grips:
        r = replay(track, frames=frames_of(track, grip))
        wrong_grip[grip] = (r.count("WARN"), r.count("BRAKE"))
    people = replay(track_with_people(scene))
    return dict(people=(people.count("WARN"), people.count("BRAKE")), people_events=[asdict(e) for e in people.events],
                wrong_grip=wrong_grip, name=scene.name, hours=result.duration_s / 3600, km=result.distance_km,
                false_fault=false_fault, ttc=lowest_ttc(track), events=[asdict(e) for e in result.events], sweep=sweep)


def _summary(rows: list[dict], thresholds: list[float], grips: list[float]) -> dict:
    events = [e for r in rows for e in r["events"]]
    return dict(scenes=len(rows), hours=sum(r["hours"] for r in rows), km=sum(r["km"] for r in rows),
                warnings=sum(e["decision"] == "WARN" for e in events),
                brakings=sum(e["decision"] == "BRAKE" for e in events),
                false_faults=sum(r["false_fault"] for r in rows),
                scenes_ttc_below_2s=sum(r["ttc"] < 2.0 for r in rows),
                with_people=[sum(r["people"][i] for r in rows) for i in (0, 1)],
                wrong_grip={str(g): [sum(r["wrong_grip"][g][i] for r in rows) for i in (0, 1)] for g in grips},
                sweep={str(t): [sum(r["sweep"][t][i] for r in rows) for i in (0, 1)] for t in thresholds})


def evaluate(path: Path, thresholds: list[float], grips: tuple = (6.0, 3.0), until: float = float("inf")) -> dict | None:
    """None if the time was over. The next call continues."""
    done = for_all_scenes(partial(_one_scene, thresholds=thresholds, grips=list(grips)), read_scenes(path),
                          path.with_name(f"real_{path.stem}.pkl"), until, extra=f"{thresholds}{grips}")
    if done is None:
        return None
    rows = [done[name] for name in sorted(done)]
    groups = {"all": rows, "training": [r for r in rows if r["name"] not in VALIDATION],
              "validation": [r for r in rows if r["name"] in VALIDATION]}
    result = {name: _summary(group, thresholds, list(grips)) for name, group in groups.items()}
    result["people_events"] = [e for r in rows for e in r["people_events"]]
    result["events"] = [e for r in rows for e in r["events"]]
    return result
