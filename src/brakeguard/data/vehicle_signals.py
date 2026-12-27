"""The recorded car's own signals from the nuScenes CAN bus expansion."""
import json
from dataclasses import dataclass
from pathlib import Path

import numpy as np


@dataclass
class VehicleSignals:
    pose_time: np.ndarray   # s, 50 Hz
    speed: np.ndarray       # m/s
    turn_rate: np.ndarray   # rad/s, left is positive
    accel_time: np.ndarray  # s, 100 Hz
    accel: np.ndarray       # m/s2

    def at(self, time_s: float) -> tuple[float, float, float]:
        """Newest values up to this time: speed, acceleration, turn rate. Never looks ahead."""
        i = max(int(np.searchsorted(self.pose_time, time_s, side="right")) - 1, 0)
        k = max(int(np.searchsorted(self.accel_time, time_s, side="right")) - 1, 0)
        return float(self.speed[i]), float(self.accel[k]), float(self.turn_rate[i])


def load_signals(root: Path, scene: str) -> VehicleSignals:
    pose = json.loads((root / "can_bus" / f"{scene}_pose.json").read_text())
    info = json.loads((root / "can_bus" / f"{scene}_zoe_veh_info.json").read_text())
    return VehicleSignals(
        pose_time=np.array([m["utime"] for m in pose]) / 1e6,
        speed=np.array([m["vel"][0] for m in pose]),
        turn_rate=np.array([m["rotation_rate"][2] for m in pose]),
        accel_time=np.array([m["utime"] for m in info]) / 1e6,
        accel=np.array([m["longitudinal_accel"] for m in info]))
