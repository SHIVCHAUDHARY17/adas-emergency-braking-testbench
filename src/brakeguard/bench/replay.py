"""Sends real driving through the CAN layer and the C controller (open loop).

Open loop: the recorded car does not react to our brake request. This measures when the
function would act in real traffic, not whether it avoids a crash.
"""
from dataclasses import dataclass, field

import numpy as np

from brakeguard.can_io.codec import CAMERA, EGO, RADAR, Sender, camera_values
from brakeguard.controller import Controller, Decision
from brakeguard.data.lead_vehicle import LeadTrack

STEP_MS = 10


@dataclass
class Event:
    scene: str
    decision: str
    start_s: float
    duration_s: float
    ego_kmh: float
    gap_m: float
    closing_kmh: float
    lead: int


@dataclass
class Replay:
    name: str
    duration_s: float
    distance_km: float
    events: list[Event] = field(default_factory=list)
    status: list = field(default_factory=list)

    def count(self, decision: str) -> int:
        return sum(e.decision == decision for e in self.events)


def frames_of(track: LeadTrack, road_grip: float = 0.0) -> list:
    """CAN frames for one scene. There is no camera detection yet, so the camera message
    repeats what the labels say. This tests the controller, not the camera."""
    senders = {name: Sender(name) for name in (EGO, RADAR, CAMERA)}
    frames = []
    end = track.time[-1]
    for t in np.arange(0.0, end, 0.02):
        frames.append((int(round(t * 1000)), senders[EGO].frame(
            Speed=float(np.interp(t, track.time, track.ego_speed)),
            Acceleration=float(np.interp(t, track.time, track.ego_accel)), RoadGrip=road_grip)))
    for t, gap, closing in zip(track.time, track.gap, track.closing):
        now, valid = int(round(t * 1000)), bool(np.isfinite(gap))
        frames.append((now, senders[RADAR].frame(Gap=float(gap) if valid else 0.0,
                                                 ClosingSpeed=float(closing) if valid else 0.0,
                                                 TargetValid=int(valid))))
        frames.append((now, senders[CAMERA].frame(**camera_values(float(gap) if valid else None))))
    frames.sort(key=lambda f: f[0])  # stable: keeps the counter order of each sender
    return frames


def run_frames(frames: list, limits: dict | None = None) -> list:
    """Feed frames into a new controller. Returns (time, decision, status frame) for every step."""
    controller = Controller(limits)
    steps, i = [], 0
    for now in range(0, frames[-1][0] + STEP_MS, STEP_MS):
        while i < len(frames) and frames[i][0] <= now:
            controller.receive(frames[i][1], now)
            i += 1
        steps.append((now, *controller.step(now)))
    return steps


def replay(track: LeadTrack, limits: dict | None = None, frames: list | None = None) -> Replay:
    steps = run_frames(frames if frames is not None else frames_of(track), limits)
    dt = np.diff(track.time, append=track.time[-1])
    result = Replay(track.name, float(track.time[-1]), float(np.sum(np.abs(track.ego_speed) * dt)) / 1000)
    result.status = [(now, status) for now, _, status in steps]
    active, start = Decision.NONE, 0
    for now, decision, _ in steps + [(steps[-1][0] + STEP_MS, Decision.NONE, None)]:
        if decision == active:
            continue
        if active != Decision.NONE:
            k = int(np.clip(np.searchsorted(track.time, start / 1000), 0, len(track.time) - 1))
            result.events.append(Event(track.name, active.name, start / 1000, (now - start) / 1000,
                                       track.ego_speed[k] * 3.6, float(track.gap[k]),
                                       float(track.closing[k]) * 3.6, int(track.lead[k])))
        active, start = decision, now
    return result


def lowest_ttc(track: LeadTrack) -> float:
    """Smallest time to collision while driving at least 2 m/s and closing at least 1 m/s."""
    relevant = np.isfinite(track.gap) & (track.closing >= 1.0) & (track.ego_speed >= 2.0)
    return float(np.min(track.gap[relevant] / track.closing[relevant])) if relevant.any() else float("inf")
