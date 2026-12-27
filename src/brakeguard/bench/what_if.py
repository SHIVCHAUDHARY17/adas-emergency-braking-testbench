"""What if the driver had looked at the phone?

We take a real recorded drive and choose a moment. From then on, the driver keeps steering
along the recorded road, but holds the speed and never brakes. All other vehicles move as they
did in reality. Many harmless drives turn into crashes this way, and we test if our function
prevents them.

Limits: other vehicles do not react to us, and our own steering stays as recorded.
"""
from dataclasses import dataclass

import numpy as np

from brakeguard.bench.simulate import STEP_MS
from brakeguard.can_io.codec import CAMERA, EGO, RADAR, Sender, camera_values, decode
from brakeguard.controller import Controller, Decision
from brakeguard.data.geometry import FRONT_M, overlaps
from brakeguard.data.label_tables import SceneLabels
from brakeguard.data.traffic import Traffic, find_target
from brakeguard.tracking.target_filter import TargetFilter

MIN_START_SPEED = 3.0                             # m/s
MAX_DURATION_S = 8.0
EXTRA_ROAD_M = 80.0                               # straight road after the end of the recording


class Road:
    """The recorded path as a line: position, heading and curve at every driven metre."""

    def __init__(self, ego: np.ndarray):
        keep = [0]
        for i in range(1, len(ego)):
            if np.hypot(*(ego[i, 1:3] - ego[keep[-1], 1:3])) > 0.3:
                keep.append(i)
        x, y, yaw = ego[keep, 1], ego[keep, 2], np.unwrap(ego[keep, 3])
        x = np.append(x, x[-1] + EXTRA_ROAD_M * np.cos(yaw[-1]))
        y = np.append(y, y[-1] + EXTRA_ROAD_M * np.sin(yaw[-1]))
        yaw = np.append(yaw, yaw[-1])
        self.metre = np.concatenate([[0.0], np.cumsum(np.hypot(np.diff(x), np.diff(y)))])
        self._x, self._y, self._yaw = x, y, yaw
        self._kept_times = ego[keep, 0]

    def start_metre(self, time_s: float) -> float:
        """How far the recorded car had driven at this time."""
        return float(np.interp(time_s, self._kept_times, self.metre[:-1]))

    def recorded_speed(self, time_s: float) -> float:
        return (self.start_metre(time_s + 0.25) - self.start_metre(time_s - 0.25)) / 0.5

    def at(self, metre):
        """x, y, heading at a driven distance."""
        return (np.interp(metre, self.metre, self._x), np.interp(metre, self.metre, self._y),
                np.interp(metre, self.metre, self._yaw))

    def curve(self, metre: float) -> float:
        a, b = max(metre - 1.5, 0.0), min(metre + 1.5, self.metre[-1])
        return float((np.interp(b, self.metre, self._yaw) - np.interp(a, self.metre, self._yaw)) / max(b - a, 0.1))


@dataclass
class Outcome:
    scene: str
    start_s: float
    speed_kmh: float
    crash_s: float | None = None        # seconds after the driver stopped reacting
    impact_kmh: float = 0.0
    vehicle: int = -1
    front: bool = True                  # False: somebody else drives into our side or back
    kind: str = ""                      # ahead, crossing or oncoming
    warned_s: float | None = None
    braked_s: float | None = None
    seen_s: float | None = None         # first time the hit vehicle was our target


def kind_of(turned: float, vehicle_speed: float) -> str:
    """How the hit vehicle moves, compared with our direction."""
    if vehicle_speed < 1.0 or np.cos(turned) > np.cos(np.radians(45)):
        return "ahead"
    return "oncoming" if np.cos(turned) < -np.cos(np.radians(45)) else "crossing"


def simulate(name: str, road: Road, traffic: Traffic, start_s: float, setup: dict,
             limits: dict | None = None, enabled: bool = True, seed: int = 1,
             crossing: bool = True, controller=None) -> Outcome | None:
    """One what-if run. Returns None if it cannot start here. controller: something else that decides."""
    speed = road.recorded_speed(traffic.start + start_s)
    if speed < MIN_START_SPEED:
        return None
    metre = road.start_metre(traffic.start + start_s)
    if overlaps(*road.at(metre), traffic.at(start_s), traffic.sizes).any():
        return None
    outcome = Outcome(name, start_s, speed * 3.6)
    sensors, vehicle = setup["sensors"], setup["vehicle"]
    rng = np.random.default_rng(seed)
    controller = (controller or Controller(limits)) if enabled else None
    senders = {name: Sender(name) for name in (EGO, RADAR, CAMERA)}
    target, target_number, first_seen = None, None, {}
    requests, in_transit, accel = [0.0] * (vehicle["brake_delay_ms"] // STEP_MS), [], 0.0
    dt = STEP_MS / 1000.0
    grip = vehicle["max_decel"] if vehicle.get("grip_known", False) else 0.0  # 0: the car does not know the road

    for now in range(0, int(min(MAX_DURATION_S, traffic.end - start_s) * 1000), STEP_MS):
        t = now / 1000.0
        others = traffic.at(start_s + t)
        if now % 50 == 0:
            x, y, yaw = road.at(metre)
            touched = np.flatnonzero(overlaps(x, y, yaw, others, traffic.sizes))
            if len(touched):
                i = touched[0]
                ahead = (others[i, 0] - x) * np.cos(yaw) + (others[i, 1] - y) * np.sin(yaw) - FRONT_M / 2
                along = others[i, 3] * np.cos(yaw) + others[i, 4] * np.sin(yaw)
                outcome.crash_s, outcome.vehicle = t, int(traffic.numbers[i])
                outcome.impact_kmh = max(speed - along, 0.0) * 3.6
                outcome.front = bool(ahead > 0 and speed > along and speed > 0.1)
                outcome.kind = kind_of(others[i, 2] - yaw, np.hypot(others[i, 3], others[i, 4]))
                outcome.seen_s = first_seen.get(outcome.vehicle)
                return outcome
        if enabled:
            if now % sensors["ego_period_ms"] == 0:
                in_transit.append((now, senders[EGO].frame(Speed=speed, Acceleration=accel, RoadGrip=grip)))
            if now % sensors["radar_period_ms"] < STEP_MS:
                found = find_target(traffic, others, *road.at(metre), speed, road.curve(metre), crossing)
                if found:
                    gap, closing, number = found
                    first_seen.setdefault(number, t)
                    if number != target_number:
                        target = TargetFilter(sensors["gap_sigma"], sensors["closing_sigma"], sensors["accel_sigma"],
                                              sensors["gap_drift_sigma"])
                        target_number = number
                    gap, closing = target.update(t, gap + rng.normal(0, sensors["gap_sigma"]),
                                                 closing + rng.normal(0, sensors["closing_sigma"]))
                    frame = senders[RADAR].frame(Gap=gap, ClosingSpeed=closing, TargetValid=1)
                else:
                    target_number = None
                    frame = senders[RADAR].frame(Gap=0, ClosingSpeed=0, TargetValid=0)
                in_transit.append((now + sensors["latency_ms"], frame))
                in_transit.append((now + sensors["latency_ms"], senders[CAMERA].frame(**camera_values(found[0] if found else None))))
            for _, frame in (m for m in in_transit if m[0] <= now):
                controller.receive(frame, now)
            in_transit = [m for m in in_transit if m[0] > now]
            decision, status = controller.step(now)
            if decision == Decision.WARN and outcome.warned_s is None:
                outcome.warned_s = t
            if decision == Decision.BRAKE and outcome.braked_s is None:
                outcome.braked_s = t
            requests.append(decode(status)["BrakeRequest"])
            wanted = min(requests.pop(0), vehicle["max_decel"])
            ramp = vehicle["brake_ramp"] * dt
            accel += float(np.clip(-wanted - accel, -ramp, ramp))
        speed = max(0.0, speed + accel * dt)
        metre += speed * dt
        if speed == 0.0:
            return outcome  # stopped without a crash
    return outcome


def run_scene(scene: SceneLabels, setup: dict, every_s: float = 1.0, limits: dict | None = None,
              crossing: bool = True, people: bool = False) -> list[tuple]:
    """All what-if runs of one scene: (without the function, with the function)."""
    road, traffic, pairs = Road(scene.ego), Traffic(scene, people), []
    if len(traffic.numbers) == 0 or road.metre[-1] < EXTRA_ROAD_M + 2:
        return pairs
    for start in np.arange(0.5, traffic.end - 2.0, every_s):
        without = simulate(scene.name, road, traffic, float(start), setup, enabled=False)
        if without is not None:
            pairs.append((without, simulate(scene.name, road, traffic, float(start), setup, limits,
                                            crossing=crossing)))
    return pairs
