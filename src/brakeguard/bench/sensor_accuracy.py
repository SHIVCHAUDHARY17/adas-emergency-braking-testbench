"""Compares camera, radar and fusion with the human labels, and replays them through the controller."""
from pathlib import Path

import numpy as np

from brakeguard.bench.replay import replay, run_frames
from brakeguard.can_io.codec import CAMERA, EGO, RADAR, Sender, decode, fault_names
from brakeguard.controller import load_limits
from brakeguard.data.label_tables import read_scenes
from brakeguard.data.lead_vehicle import LeadTrack, lead_track
from brakeguard.data.vehicle_signals import load_signals
from brakeguard.perception.fusion import SensorRun, run_scene

RANGES = [(0, 20), (20, 40), (40, 80)]


def agrees(measured: np.ndarray, label: np.ndarray) -> np.ndarray:
    """Same vehicle: at most 3 m or 15 % apart, whichever is larger."""
    with np.errstate(invalid="ignore"):
        return np.abs(measured - label) <= np.maximum(3.0, 0.15 * label)


def compare(gap: np.ndarray, closing: np.ndarray | None, label: LeadTrack) -> dict:
    truth, has, seen = label.gap, np.isfinite(label.gap) & (label.gap < 80), np.isfinite(gap)
    good = has & agrees(gap, truth)
    counts = dict(labelled=int(has.sum()), found=int(good.sum()),
                  wrong_vehicle=int((has & seen & ~good).sum()), nothing=int((has & ~seen).sum()),
                  extra=int((~np.isfinite(truth) & seen).sum()), empty=int((~np.isfinite(truth)).sum()))
    return dict(counts=counts, gap_error=gap[good] - truth[good], at=truth[good],
                labelled_at=truth[has], found_at=good[has],
                closing_error=(closing[good] - label.closing[good]) if closing is not None else None)


def summary(parts: list[dict]) -> dict:
    total = {k: sum(p["counts"][k] for p in parts) for k in parts[0]["counts"]}
    error, at = np.concatenate([p["gap_error"] for p in parts]), np.concatenate([p["at"] for p in parts])
    labelled_at = np.concatenate([p["labelled_at"] for p in parts])
    found_at = np.concatenate([p["found_at"] for p in parts])
    middle = lambda v: float(np.median(np.abs(v))) if len(v) else None
    ranges = []
    for low, high in RANGES:
        here, there = (at >= low) & (at < high), (labelled_at >= low) & (labelled_at < high)
        ranges.append(dict(range=f"{low}-{high} m", labelled=int(there.sum()),
                           found_percent=float(100 * found_at[there].mean()) if there.any() else None,
                           gap_error_m=middle(error[here])))
    closing = [p["closing_error"] for p in parts if p["closing_error"] is not None]
    return dict(**total, found_percent=100 * total["found"] / total["labelled"],
                extra_percent=100 * total["extra"] / total["empty"], gap_error_m=middle(error),
                closing_error_ms=middle(np.concatenate(closing)) if closing else None, ranges=ranges)


def as_track(run: SensorRun, gap: np.ndarray, closing: np.ndarray) -> LeadTrack:
    return LeadTrack(run.name, run.time, run.ego_speed, run.ego_accel, gap, closing,
                     np.where(np.isfinite(gap), 0, -1))


def sensor_frames(run: SensorRun, blind: bool = False) -> list:
    """CAN frames from the real sensors: what the radar sees, and separately what the camera sees.

    blind: the radar still sends correct messages, but never a target.
    """
    senders = {name: Sender(name) for name in (EGO, RADAR, CAMERA)}
    frames = [(int(round(t * 1000)), senders[EGO].frame(Speed=float(np.interp(t, run.time, run.ego_speed)),
                                                        Acceleration=float(np.interp(t, run.time, run.ego_accel))))
              for t in np.arange(0.0, run.time[-1], 0.02)]
    for t, gap, closing, camera, fused in zip(run.time, run.radar_gap, run.radar_closing, run.camera_gap, run.fused_gap):
        now = int(round(t * 1000))
        seen = np.isfinite(gap) and not blind
        frames.append((now, senders[RADAR].frame(Gap=float(gap), ClosingSpeed=float(closing), TargetValid=1) if seen
                       else senders[RADAR].frame()))
        frames.append((now, senders[CAMERA].frame(VehicleAhead=int(np.isfinite(fused) and seen),
                                                  Distance=max(float(camera), 1.0) if np.isfinite(camera) else 0)))
    return sorted(frames, key=lambda f: f[0])


def longest_disagreement(run: SensorRun, max_gap: float, min_speed: float) -> float:
    """Seconds in one piece in which the camera sees a close vehicle and the radar sees nothing."""
    apart = (run.camera_gap <= max_gap) & ~np.isfinite(run.radar_gap) & (run.ego_speed >= min_speed)
    longest = current = 0.0
    for dt, now in zip(np.diff(run.time), apart[1:]):
        current = current + float(dt) if now else 0.0
        longest = max(longest, current)
    return longest


def blind_radar(run: SensorRun, label: LeadTrack) -> dict:
    """Does the controller notice a blind radar, and does it stay quiet with a healthy one?"""
    limits = load_limits()
    reports = lambda blind: [now for now, _, status in run_frames(sensor_frames(run, blind))
                             if "radar blind" in fault_names(decode(status)["Faults"])]
    healthy, blinded = reports(False), reports(True)
    needed = (label.gap <= limits["blind_max_gap_m"]) & (run.ego_speed >= limits["min_ego_speed"])
    first = float(run.time[needed][0]) if needed.any() else None
    return dict(scene=run.name, false_report=bool(healthy), vehicle_close_s=first,
                reported_s=blinded[0] / 1000 if blinded else None, close_share=float(needed.mean()),
                longest_disagreement_s=longest_disagreement(run, limits["blind_max_gap_m"], limits["min_ego_speed"]))


def evaluate_sensors(nusc, root: Path, outputs: Path) -> tuple[dict, list[SensorRun]]:
    labels = {s.name: lead_track(s) for s in read_scenes(outputs / "scenes_v1.0-mini.npz")}
    parts = {"camera only": [], "radar only": [], "radar + camera": []}
    events = {"radar only": [], "radar + camera": []}
    speed_errors, runs, blind = [], [], []
    for scene in nusc.scene:
        name = scene["name"]
        run = run_scene(nusc, scene, load_signals(root, name), outputs / f"boxes_{name}.npz")
        label = labels[name]
        if len(run.time) != len(label.time) or np.abs(run.time - label.time).max() > 1e-3:
            raise ValueError(f"{name}: sensor and label times do not match")
        runs.append(run)
        parts["camera only"].append(compare(run.camera_alone_gap, None, label))
        parts["radar only"].append(compare(run.radar_gap, run.radar_closing, label))
        parts["radar + camera"].append(compare(run.fused_gap, run.fused_closing, label))
        speed_errors.append(run.ego_speed - label.ego_speed)
        blind.append(blind_radar(run, label))
        for kind, gap, closing in (("radar only", run.radar_gap, run.radar_closing),
                                   ("radar + camera", run.fused_gap, run.fused_closing)):
            events[kind] += [vars(e) for e in replay(as_track(run, gap, closing)).events]
    result = dict(scenes=len(runs), measurements=sum(len(r.time) for r in runs),
                  own_speed_error_ms=float(np.median(np.abs(np.concatenate(speed_errors)))),
                  methods={k: summary(v) for k, v in parts.items()}, events=events, blind_radar=blind)
    return result, runs
