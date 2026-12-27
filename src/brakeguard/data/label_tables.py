"""Reads the large nuScenes JSON tables as a stream, one record at a time.

The normal toolkit loads all tables into memory. For the 850-scene set that is over
2.5 GB of text, too much for a laptop with 8 GB. Here we keep only what we need.
"""
import json
from array import array
from collections.abc import Iterator
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

CHUNK = 8 * 1024 * 1024
BETWEEN_RECORDS = b"\n},\n{\n"
PEOPLE_FROM = 1_000_000  # object numbers from here on are people
TWO_WHEELERS = ("vehicle.bicycle", "vehicle.motorcycle")


def stream_records(path: Path, must_contain: bytes = b"") -> Iterator[dict]:
    """Yield records of a nuScenes table. Records without `must_contain` are skipped unread."""
    def parse(raw: bytes):
        return json.loads(b"{" + raw + b"}")

    with open(path, "rb") as file:
        rest = file.read(CHUNK).replace(b"\r", b"")  # line ends of Windows
        while b"{" not in rest:
            block = file.read(CHUNK)
            if not block:
                return  # empty table
            rest += block.replace(b"\r", b"")
        rest = rest[rest.index(b"{") + 1:]
        while True:
            block = file.read(CHUNK)
            parts = (rest + block.replace(b"\r", b"")).split(BETWEEN_RECORDS)
            rest = parts.pop()
            for raw in parts:
                if must_contain in raw:
                    yield parse(raw)
            if not block:
                break
    last = rest[:rest.rindex(b"}")]
    if last.strip() and must_contain in last:
        yield parse(last)


def yaw_of(q: list[float]) -> float:
    """Heading angle from a quaternion (w, x, y, z)."""
    w, x, y, z = q
    return float(np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))


@dataclass
class SceneLabels:
    """Everything needed from one scene. Positions are in world coordinates, times in seconds."""
    name: str
    sample_times: np.ndarray   # (S,)
    ego: np.ndarray            # (R, 4) time, x, y, yaw at every front radar measurement
    objects: np.ndarray        # (A, 7) sample index, object number, x, y, yaw, width, length
    radar_x: float             # radar position in front of the rear axle
    people: np.ndarray = field(default_factory=lambda: np.empty((0, 7)))  # like objects
    two_wheelers: np.ndarray = field(default_factory=lambda: np.empty(0, dtype=int))  # object numbers


def load_scenes(tables: Path) -> list[SceneLabels]:
    """Load labels of vehicles and people, and car positions, of all scenes in one table folder."""
    category = {c["token"]: c["name"] for c in stream_records(tables / "category.json")}
    vehicles, people, two_wheelers = {}, {}, set()
    for i in stream_records(tables / "instance.json"):
        name = category.get(i["category_token"], "")
        if name.startswith("vehicle."):
            vehicles[i["token"]] = len(vehicles)
            if name in TWO_WHEELERS:
                two_wheelers.add(vehicles[i["token"]])
        elif name.startswith("human."):
            people[i["token"]] = PEOPLE_FROM + len(people)
    scenes = list(stream_records(tables / "scene.json"))
    scene_index = {s["token"]: n for n, s in enumerate(scenes)}

    samples_of = [[] for _ in scenes]
    for s in stream_records(tables / "sample.json"):
        samples_of[scene_index[s["scene_token"]]].append((s["timestamp"], s["token"]))
    where = {}  # sample token -> (scene, position in the scene)
    for n, rows in enumerate(samples_of):
        rows.sort()
        where.update({token: (n, k) for k, (_, token) in enumerate(rows)})

    # Front radar measurements, including those between two labelled moments.
    radar_mount = {}
    pose_to_scene = {}
    for d in stream_records(tables / "sample_data.json", must_contain=b"/RADAR_FRONT/"):
        n = where[d["sample_token"]][0]
        pose_to_scene[d["ego_pose_token"]] = n
        radar_mount[n] = d["calibrated_sensor_token"]
    mounts = {c["token"]: c["translation"][0] for c in stream_records(tables / "calibrated_sensor.json")
              if c["token"] in set(radar_mount.values())}

    ego = [array("d") for _ in scenes]
    for p in stream_records(tables / "ego_pose.json"):
        n = pose_to_scene.get(p["token"])
        if n is not None:
            ego[n].extend((p["timestamp"] / 1e6, *p["translation"][:2], yaw_of(p["rotation"])))

    objects, walkers = [array("d") for _ in scenes], [array("d") for _ in scenes]
    for a in stream_records(tables / "sample_annotation.json"):
        number = vehicles.get(a["instance_token"], people.get(a["instance_token"]))
        if number is None or a["num_lidar_pts"] + a["num_radar_pts"] == 0:
            continue  # neither vehicle nor person, or no sensor could see it
        n, k = where[a["sample_token"]]
        (walkers if number >= PEOPLE_FROM else objects)[n].extend((k, number, *a["translation"][:2], yaw_of(a["rotation"]), a["size"][0], a["size"][1]))

    result = []
    for n, scene in enumerate(scenes):
        track = np.array(ego[n]).reshape(-1, 4)
        result.append(SceneLabels(
            name=scene["name"], sample_times=np.array([t for t, _ in samples_of[n]]) / 1e6,
            ego=track[np.argsort(track[:, 0])], objects=np.array(objects[n]).reshape(-1, 7),
            radar_x=mounts[radar_mount[n]], people=np.array(walkers[n]).reshape(-1, 7),
            two_wheelers=np.array(sorted(two_wheelers & set(objects[n][1::7])), dtype=int)))
    return result


def save_scenes(path: Path, scenes: list[SceneLabels]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    data = {"names": np.array([s.name for s in scenes]), "radar_x": np.array([s.radar_x for s in scenes])}
    for n, s in enumerate(scenes):
        data |= {f"t{n}": s.sample_times, f"e{n}": s.ego, f"o{n}": s.objects, f"p{n}": s.people,
                 f"w{n}": s.two_wheelers}
    np.savez_compressed(path, **data)


def read_scenes(path: Path) -> list[SceneLabels]:
    with np.load(path) as data:
        return [SceneLabels(str(name), data[f"t{n}"], data[f"e{n}"], data[f"o{n}"], float(data["radar_x"][n]),
                            data[f"p{n}"], data[f"w{n}"])
                for n, name in enumerate(data["names"])]
