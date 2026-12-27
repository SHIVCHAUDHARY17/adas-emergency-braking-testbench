"""Checks the vehicle finder with small made-up scenes where we know the answer."""
import json

import numpy as np
import pytest

from brakeguard.data.label_tables import SceneLabels, load_scenes, read_scenes, save_scenes, stream_records
from brakeguard.data.lead_vehicle import lead_track


def scene(vehicles, ego_speed=10.0, heading=0.0):
    """Ego drives straight. vehicles: list of (forward, left, forward speed, turned angle)."""
    c, s = np.cos(heading), np.sin(heading)
    t = np.arange(0, 4.01, 0.077)
    ego = np.column_stack([t, ego_speed * t * c, ego_speed * t * s, np.full(len(t), heading)])
    labels = np.arange(0, 4.51, 0.5)
    rows = []
    for number, (forward, left, speed, turned) in enumerate(vehicles):
        for k, lt in enumerate(labels):
            f = forward + speed * lt
            rows.append([k, number, f * c - left * s, f * s + left * c, heading + turned, 2.0, 4.0])
    return SceneLabels("test", labels, ego, np.array(rows).reshape(-1, 7), radar_x=3.4)


@pytest.mark.parametrize("heading", [0.0, 1.0, 3.1])
def test_gap_and_closing_speed(heading):
    track = lead_track(scene([(50.0, 0.0, 4.0, 0.0)], heading=heading))
    # Centre 50 m ahead, half length 2 m, radar 3.4 m ahead of the axle.
    assert track.gap[0] == pytest.approx(50 - 2 - 3.4, abs=1e-6)
    assert track.closing[5:-5] == pytest.approx(np.full(len(track.time) - 10, 6.0), abs=1e-6)


def test_other_lane_and_oncoming_are_ignored():
    assert np.isnan(lead_track(scene([(50.0, 3.5, 4.0, 0.0)])).gap).all()
    assert np.isnan(lead_track(scene([(80.0, 0.0, -8.0, np.pi)])).gap).all()


def test_nearest_vehicle_wins():
    track = lead_track(scene([(70.0, 0.0, 10.0, 0.0), (40.0, 0.0, 10.0, 0.0)]))
    assert (track.lead == 1).all()


def test_vehicle_across_the_road_uses_its_width():
    track = lead_track(scene([(50.0, 0.0, 0.0, np.pi / 2)]))
    assert track.gap[0] == pytest.approx(50 - 1 - 3.4, abs=1e-6)


def test_missing_labels_are_not_bridged():
    made = scene([(60.0, 0.0, 10.0, 0.0)])
    made.objects = made.objects[(made.objects[:, 0] < 2) | (made.objects[:, 0] > 5)]
    track = lead_track(made)
    middle = (track.time > 0.6) & (track.time < 2.9)
    assert np.isnan(track.gap[middle]).all() and np.isfinite(track.gap[0])


@pytest.mark.parametrize("line_end", ["\n", "\r\n"], ids=["Linux", "Windows"])
@pytest.mark.parametrize("chunk", [7, 64, 8 * 1024 * 1024])
def test_stream_reads_the_same_as_json(tmp_path, monkeypatch, chunk, line_end):
    monkeypatch.setattr("brakeguard.data.label_tables.CHUNK", chunk)
    rows = [{"token": f"t{i}", "nested": {"a": [i, 1.5]}, "filename": "a/RADAR_FRONT/b" if i % 2 else "x"}
            for i in range(20)]
    path = tmp_path / "table.json"
    path.write_bytes(json.dumps(rows, indent=0).replace("\n", line_end).encode())
    assert list(stream_records(path)) == rows
    assert list(stream_records(path, must_contain=b"/RADAR_FRONT/")) == rows[1::2]


def test_load_and_save(fake_nuscenes, tmp_path):
    scenes = load_scenes(fake_nuscenes / "v1.0-mini")
    assert scenes[0].name == "scene-0061" and scenes[0].ego.shape == (2, 4)
    save_scenes(tmp_path / "s.npz", scenes)
    again = read_scenes(tmp_path / "s.npz")[0]
    assert again.people.shape == (0, 7) and len(again.two_wheelers) == 0
    assert np.array_equal(again.ego, scenes[0].ego) and again.radar_x == scenes[0].radar_x


def turning_scene(turn_rate, vehicle):
    """Ego drives a circle to the left at 10 m/s from (0, 0). One vehicle stands still."""
    t = np.arange(0, 1.01, 0.077)
    radius = 10.0 / turn_rate
    yaw = turn_rate * t
    ego = np.column_stack([t, radius * np.sin(yaw), radius * (1 - np.cos(yaw)), yaw])
    labels = np.arange(0, 1.51, 0.5)
    rows = np.array([[k, 0, *vehicle, 2.0, 4.0] for k in range(len(labels))])
    return SceneLabels("turn", labels, ego, rows, radar_x=3.4)


def test_path_follows_the_curve():
    radius, angle = 25.0, 0.8
    on_path = (radius * np.sin(angle), radius * (1 - np.cos(angle)), angle)
    track = lead_track(turning_scene(0.4, on_path))
    assert track.gap[5] == pytest.approx(radius * angle - 10 * track.time[5] - 2 - 3.4, abs=0.15)
    straight_ahead = (20.0, 0.0, 0.0)
    assert np.isnan(lead_track(turning_scene(0.4, straight_ahead)).gap[5])


def test_long_truck_at_an_angle_beside_the_road():
    """From scene-0171: a 17 m truck, slightly turned, next to us. Only its far corner reaches into
    our path. The first version combined its nearest point with its widest point and reported 0 m."""
    made = scene([(9.1, -2.7, 0.0, np.radians(-175))], ego_speed=0.0)
    made.objects[:, 5:] = [2.8, 17.3]
    far_corner = 9.1 + 17.3 / 2 * np.cos(np.radians(5)) - 2.8 / 2 * np.sin(np.radians(5)) - 3.4
    assert lead_track(made).gap[0] == pytest.approx(far_corner, abs=0.1)
