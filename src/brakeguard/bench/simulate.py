"""Closed-loop simulation: the controller's brake request changes how the car moves.

Simple on purpose: both cars drive in one line, and the brakes have a delay, a ramp
and a maximum. Sensor values get random errors from a fixed seed.
"""
from dataclasses import dataclass, field

import numpy as np
import yaml

from brakeguard.can_io.codec import CAMERA, EGO, RADAR, Sender, camera_values, decode
from brakeguard.config import PROJECT_ROOT
from brakeguard.controller import Controller, Decision
from brakeguard.tracking.target_filter import TargetFilter

STEP_MS = 10


def load_scenarios() -> dict:
    return yaml.safe_load((PROJECT_ROOT / "configs" / "scenarios.yaml").read_text(encoding="utf-8"))


@dataclass
class Result:
    name: str
    kind: str
    impact_kmh: float = 0.0          # 0 means no collision
    first_warn_s: float | None = None
    first_brake_s: float | None = None
    closest_m: float = float("inf")
    trace: list = field(default_factory=list)     # time, gap, ego km/h, lead km/h, decision
    received: list = field(default_factory=list)  # all input frames, for the CAN log
    status: list = field(default_factory=list)    # all controller output frames

    @property
    def avoided(self) -> bool:
        return self.impact_kmh == 0.0

    @property
    def warn_lead_s(self) -> float | None:
        if self.first_brake_s is None or self.first_warn_s is None:
            return None
        return self.first_brake_s - self.first_warn_s


def run(scenario: dict, setup: dict, limits: dict | None = None, enabled: bool = True,
        fault=None, seed: int = 1, duration_s: float = 16.0, noise: bool = True, controller=None) -> Result:
    """fault: optional function(time_ms, message_name, frame) -> list of frames to deliver.
    controller: something else that decides, for example the simulated chip.
    """
    sensors, vehicle = setup["sensors"], setup["vehicle"]
    rng = np.random.default_rng(seed)
    error = (lambda sigma: rng.normal(0, sigma)) if noise else (lambda sigma: 0.0)
    lost = sensors.get("lost_share", 0.0)  # share of radar messages that never arrive
    controller = controller or Controller(limits)
    target = TargetFilter(sensors["gap_sigma"], sensors["closing_sigma"], sensors["accel_sigma"],
                          sensors["gap_drift_sigma"])
    senders = {name: Sender(name) for name in (EGO, RADAR, CAMERA)}
    result = Result(scenario["name"], scenario["kind"])

    ego_v, lead_v = scenario["ego_kmh"] / 3.6, scenario["lead_kmh"] / 3.6
    gap, ego_a = float(scenario["gap_m"]), 0.0
    requests = [0.0] * (vehicle["brake_delay_ms"] // STEP_MS)  # brake request waits here
    in_transit = []  # (arrival time, message name, frame)
    driver_braking = False
    grip = vehicle["max_decel"] if vehicle.get("grip_known", False) else 0.0  # 0: the car does not know the road
    dt = STEP_MS / 1000.0

    for now in range(0, int(duration_s * 1000), STEP_MS):
        t = now / 1000.0
        # Sensors measure now; the message arrives after the latency.
        if now % sensors["ego_period_ms"] == 0:
            in_transit.append((now, EGO, senders[EGO].frame(Speed=ego_v, Acceleration=ego_a, RoadGrip=grip)))
        if now % sensors["radar_period_ms"] < STEP_MS:
            if gap <= sensors["range_m"]:
                g, c = target.update(t, max(gap + sensors.get("gap_offset_m", 0.0) + error(sensors["gap_sigma"]), 0.0),
                                     (ego_v - lead_v) * sensors.get("closing_scale", 1.0)
                                     + error(sensors["closing_sigma"]))
                frame = senders[RADAR].frame(Gap=g, ClosingSpeed=c, TargetValid=1)
            else:
                frame = senders[RADAR].frame(Gap=0, ClosingSpeed=0, TargetValid=0)
            if not lost or rng.random() >= lost:
                in_transit.append((now + sensors["latency_ms"], RADAR, frame))
        if now % sensors["camera_period_ms"] < STEP_MS:
            in_transit.append((now + sensors["latency_ms"], CAMERA,
                               senders[CAMERA].frame(**camera_values(gap if gap <= sensors["range_m"] else None))))

        arrived = [m for m in in_transit if m[0] <= now]
        in_transit = [m for m in in_transit if m[0] > now]
        for _, name, frame in arrived:
            for delivered in (fault(now, name, frame) if fault else [frame]):
                result.received.append((now, delivered))
                controller.receive(delivered, now)
        decision, status = controller.step(now)
        result.status.append((now, status))
        if decision == Decision.WARN and result.first_warn_s is None:
            result.first_warn_s = t
        if decision == Decision.BRAKE and result.first_brake_s is None:
            result.first_brake_s = t

        # The driver of the ego car.
        if gap <= scenario.get("driver_brakes_at_m", -1.0) or t >= scenario.get("driver_brakes_at_s", np.inf):
            driver_braking = True
        wanted = scenario.get("driver_decel", 0.0) if driver_braking else 0.0
        requests.append(decode(status)["BrakeRequest"] if enabled else 0.0)
        wanted = min(max(wanted, requests.pop(0)), vehicle["max_decel"])
        change = np.clip(-wanted - ego_a, -vehicle["brake_ramp"] * dt, vehicle["brake_ramp"] * dt)
        ego_a = float(ego_a + change)

        lead_a = -scenario.get("lead_decel", 0.0) if t >= scenario.get("lead_brakes_at_s", np.inf) else 0.0
        if now % 50 == 0:
            result.trace.append((t, gap, ego_v * 3.6, lead_v * 3.6, int(decision)))
        gap += (lead_v - ego_v) * dt
        ego_v = max(0.0, ego_v + ego_a * dt)
        if ego_v == 0.0:
            ego_a = max(ego_a, 0.0)
        lead_v = max(0.0, lead_v + lead_a * dt)
        result.closest_m = min(result.closest_m, gap)
        if gap <= 0.0:
            result.impact_kmh = (ego_v - lead_v) * 3.6
            result.closest_m = 0.0
            break
        if ego_v == 0.0 and t > 1.0:
            break
    return result
