"""Builds a tiny made-up dataset in nuScenes format, so tests never need the real one."""
import json
import struct

import pytest
from PIL import Image

RADAR_HEADER = """# .PCD v0.7 - Point Cloud Data file format
VERSION 0.7
FIELDS x y z dyn_prop id rcs vx vy vx_comp vy_comp is_quality_valid ambig_state x_rms y_rms invalid_state pdh0 vx_rms vy_rms
SIZE 4 4 4 1 2 4 4 4 4 4 1 1 1 1 1 1 1 1
TYPE F F F I I F F F F F I I I I I I I I
COUNT 1 1 1 1 1 1 1 1 1 1 1 1 1 1 1 1 1 1
WIDTH {n}
HEIGHT 1
VIEWPOINT 0 0 0 1 0 0 0
POINTS {n}
DATA binary
"""


def radar_file(points):
    """points: list of (x, y, invalid_state)."""
    body = b"".join(
        struct.pack("<fffbhfffffbbbbbbbb", x, y, 0.0, 0, 1, 5.0, 1.0, 0.0, 2.0, 0.0, 1, 3, 1, 1, bad, 1, 1, 1)
        for x, y, bad in points
    )
    return RADAR_HEADER.format(n=len(points)).encode() + body + b"\0" * 8


@pytest.fixture
def fake_nuscenes(tmp_path):
    """One scene, two samples 1 s apart. Radar is 12 ms and 32 ms late. The car drives 10 m/s."""
    root = tmp_path / "nuscenes"
    for name in ["v1.0-mini", "samples/RADAR_FRONT", "samples/CAM_FRONT", "sweeps", "maps", "can_bus"]:
        (root / name).mkdir(parents=True)
    (root / "sweeps" / "placeholder").write_text("")
    Image.new("L", (10, 10)).save(root / "maps" / "m.png")
    Image.new("RGB", (1600, 900)).save(root / "samples" / "CAM_FRONT" / "a.jpg")
    (root / "samples" / "RADAR_FRONT" / "a.pcd").write_bytes(radar_file([(20, 1, 0), (30, 0, 0), (40, 0, 4)]))

    sample_data, samples, poses = [], [], []
    for i, late_us in enumerate([12_000, 32_000]):
        start = 1_000_000 * (i + 1)
        samples.append(dict(token=f"s{i}", timestamp=start, prev="s0" if i else "", next="" if i else "s1",
                            scene_token="sc"))
        poses.append(dict(token=f"e{i}", timestamp=start, rotation=[1, 0, 0, 0], translation=[10.0 * i, 0, 0]))
        for sensor, offset, file in [("cam", 0, "samples/CAM_FRONT/a.jpg"),
                                     ("rad", late_us, "samples/RADAR_FRONT/a.pcd")]:
            sample_data.append(dict(token=f"{sensor}{i}", sample_token=f"s{i}", ego_pose_token=f"e{i}",
                                    calibrated_sensor_token=sensor, timestamp=start + offset, fileformat="",
                                    is_key_frame=True, height=900, width=1600, filename=file, prev="", next=""))
    tables = dict(
        category=[], attribute=[], visibility=[], instance=[], sample_annotation=[],
        sensor=[dict(token="cam", channel="CAM_FRONT", modality="camera"),
                dict(token="rad", channel="RADAR_FRONT", modality="radar")],
        calibrated_sensor=[dict(token=t, sensor_token=t, translation=[0, 0, 0], rotation=[1, 0, 0, 0],
                                camera_intrinsic=[]) for t in ("cam", "rad")],
        ego_pose=poses,
        log=[dict(token="l", logfile="", vehicle="", date_captured="", location="")],
        scene=[dict(token="sc", name="scene-0061", description="", log_token="l", nbr_samples=2,
                    first_sample_token="s0", last_sample_token="s1")],
        sample=samples, sample_data=sample_data,
        map=[dict(token="m", log_tokens=["l"], category="", filename="maps/m.png")],
    )
    for name, rows in tables.items():
        (root / "v1.0-mini" / f"{name}.json").write_text(json.dumps(rows, indent=0))  # same layout as the real files
    (root / "can_bus" / "scene-0061_pose.json").write_text(
        json.dumps([dict(vel=[10.0, 0, 0], utime=1), dict(vel=[5.0, 0, 0], utime=2)]))
    return root


@pytest.fixture
def straight_road():
    """The car drives 15 m/s towards a stopped car and does not brake."""
    import numpy as np

    from brakeguard.data.lead_vehicle import LeadTrack

    t = np.arange(0, 5, 0.077)
    n = len(t)
    return LeadTrack("made-up", t, np.full(n, 15.0), np.zeros(n), np.maximum(75 - 15 * t, 0.0),
                     np.full(n, 15.0), np.zeros(n, dtype=int))
