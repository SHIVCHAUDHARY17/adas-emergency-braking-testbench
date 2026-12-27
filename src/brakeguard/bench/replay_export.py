"""Records what happens in a what-if run, so that a page can show it from above.

It only listens: road and traffic note every question that the simulation asks. So the run itself is
exactly the one from what_if.py.
"""
import numpy as np

from brakeguard.bench.what_if import MAX_DURATION_S, Outcome, Road, simulate
from brakeguard.data.geometry import CAR_WIDTH_M, FRONT_M, REAR_M
from brakeguard.data.label_tables import PEOPLE_FROM, SceneLabels
from brakeguard.data.traffic import Traffic

FRAME_S = 0.1
NEAR_M = 55.0  # objects further away are left out


class ListeningTraffic(Traffic):
    now = None

    def at(self, t: float) -> np.ndarray:
        self.now = t
        return super().at(t)


class ListeningRoad(Road):
    def __init__(self, ego: np.ndarray, traffic: ListeningTraffic):
        super().__init__(ego)
        self.traffic, self.poses = traffic, {}

    def at(self, metre):
        pose = super().at(metre)
        if self.traffic.now is not None and np.ndim(metre) == 0:
            self.poses.setdefault(round(self.traffic.now, 3), tuple(float(v) for v in pose))
        return pose


def record(scene: SceneLabels, start_s: float, setup: dict, enabled: bool, people: bool) -> tuple[Outcome, np.ndarray]:
    """The outcome, and our own position (x, y, heading) every 0.1 s. After the end, we stay where we are."""
    traffic = ListeningTraffic(scene, people)
    road = ListeningRoad(scene.ego, traffic)
    outcome = simulate(scene.name, road, traffic, start_s, setup, enabled=enabled)
    if outcome is None:
        raise ValueError(f"{scene.name} cannot start at {start_s} s")
    times = np.array(sorted(t for t in road.poses if t >= start_s))
    poses = np.array([road.poses[t] for t in times])
    wanted = start_s + np.arange(0, min(MAX_DURATION_S, traffic.end - start_s), FRAME_S)
    return outcome, np.column_stack([np.interp(wanted, times, np.unwrap(poses[:, 2]) if k == 2 else poses[:, k]) for k in range(3)])


def export(scene: SceneLabels, start_s: float, setup: dict, people: bool = False) -> dict:
    """Everything the page needs for one run. The start is at (0, 0), and we first drive to the right."""
    without, path_without = record(scene, start_s, setup, False, people)
    with_it, path_with = record(scene, start_s, setup, True, people)
    x0, y0, turn = path_without[0]
    c, s = np.cos(-turn), np.sin(-turn)

    def local(poses):
        dx, dy = poses[:, 0] - x0, poses[:, 1] - y0
        return np.round(np.column_stack([dx * c - dy * s, dx * s + dy * c, poses[:, 2] - turn]), 2)

    traffic, others = Traffic(scene, people), []
    frames = start_s + np.arange(len(path_with)) * FRAME_S
    states = np.array([traffic.at(t) for t in frames])
    for i, number in enumerate(traffic.numbers):
        poses = states[:, i, :3]
        known = np.isfinite(poses[:, 0])
        apart = [np.hypot(poses[:, 0] - p[:, 0], poses[:, 1] - p[:, 1]) for p in (path_without, path_with)]
        if not known.any() or np.nanmin(apart) > NEAR_M:
            continue
        moved = local(np.where(known[:, None], poses, np.nan))
        parked = known.all() and np.hypot(*np.ptp(moved[:, :2], axis=0)) < 0.5
        rows = [None if not k else [float(v) for v in m] for k, m in zip(known, moved)]
        others.append(dict(size=[round(float(v), 2) for v in traffic.sizes[i]], person=bool(number >= PEOPLE_FROM),
                           hit=int(number) in (without.vehicle, with_it.vehicle), at=rows[:1] if parked else rows))
    result = lambda o: dict(crash=o.crash_s, impact=round(o.impact_kmh), warned=o.warned_s, braked=o.braked_s)
    return dict(speed=round(without.speed_kmh), frame=FRAME_S, car=[CAR_WIDTH_M, FRONT_M, REAR_M], others=others,
                without=result(without) | dict(path=local(path_without).tolist()),
                with_it=result(with_it) | dict(path=local(path_with).tolist()))
