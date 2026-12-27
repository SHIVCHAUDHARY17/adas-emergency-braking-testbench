import numpy as np
import pytest

from brakeguard.perception.camera_detector import decode_output, prepare
from brakeguard.perception.fusion import ground_position, matching_boxes
from brakeguard.perception.radar_projection import Pose
from brakeguard.perception.radar_tracks import RadarTracker, group, usable_points
from tests.test_radar_projection import INTRINSIC, LOOK_FORWARD


def radar_array(rows):
    """rows: forward, left, stored forward speed."""
    points = np.zeros((18, len(rows)))
    for i, (forward, left, speed) in enumerate(rows):
        points[0, i], points[1, i], points[6, i] = forward, left, speed
    return points


def test_closing_speed_from_the_side():
    # We drive 10 m/s past a standing object at 30 degrees. Radar sees 10 * cos(30), and
    # nuScenes stores its forward part: 10 * cos(30)^2 = 7.5 m/s.
    a = np.radians(30)
    found = usable_points(radar_array([(20 * np.cos(a), 20 * np.sin(a), -7.5)]))
    assert found[0, 2] == pytest.approx(10.0)


def test_points_of_one_car_become_one_object():
    objects = group(np.array([[20.0, -0.5, 5.0], [20.6, 0.4, 5.1], [21.5, 0.0, 4.9], [20.2, 5.0, 5.0], [20.1, 0.1, -8]]))
    assert len(objects) == 3
    assert objects[0] == pytest.approx([20.0, 0.0, 5.0])


def test_track_needs_three_hits_and_survives_short_gaps():
    tracker = RadarTracker()
    seen = lambda k: np.array([[30 - 0.77 * k, 0.0, 10.0]])
    assert [len(tracker.update(0.077 * k, seen(k), 0.0)) for k in range(3)] == [0, 0, 1]
    number = tracker.tracks[0].number
    nothing = np.empty((0, 3))
    assert len(tracker.update(0.077 * 3, nothing, 0.0)) == 1
    back = tracker.update(0.077 * 4, seen(4), 0.0)
    assert len(back) == 1 and back[0].number == number
    assert back[0].state[0] == pytest.approx(30 - 0.77 * 4, abs=0.05)
    for k in range(5, 9):
        left = tracker.update(0.077 * k, nothing, 0.0)
    assert left == []


def test_track_follows_when_we_turn():
    """A standing object ahead moves to the right while we turn left."""
    tracker, turn = RadarTracker(), 0.4
    for k in range(20):
        angle = -turn * 0.077 * k
        tracker.update(0.077 * k, np.array([[20 * np.cos(angle), 20 * np.sin(angle), 0.0]]), turn)
    assert len(tracker.tracks) == 1 and tracker.tracks[0].hits == 20


CAMERA = Pose(LOOK_FORWARD, np.array([1.7, 0.0, 1.5]))


def test_distance_from_the_image():
    # Road 20 m in front of the camera, camera 1.5 m high: 1000 * 1.5 / 20 = 75 pixels below the middle.
    boxes = np.array([[700.0, 400.0, 900.0, 525.0]])
    assert ground_position(boxes, CAMERA, INTRINSIC)[0] == pytest.approx([21.7, 0.0], abs=1e-6)


def test_box_above_the_horizon_has_no_distance():
    assert np.isnan(ground_position(np.array([[700.0, 100.0, 900.0, 300.0]]), CAMERA, INTRINSIC)).all()


def test_radar_object_must_match_box_and_distance():
    boxes = np.array([[700.0, 400.0, 900.0, 525.0]])
    road = ground_position(boxes, CAMERA, INTRINSIC)
    assert matching_boxes(np.array([800.0, 480.0]), 21.0, boxes, road)
    assert not matching_boxes(np.array([1000.0, 480.0]), 21.0, boxes, road)
    # A cone 6 m away in front of a car 21 m away is not the car.
    assert not matching_boxes(np.array([800.0, 480.0]), 6.0, boxes, road)


def test_detector_output_is_decoded():
    """One made-up detection in the 8-pixel grid, cell (10, 20), 16 x 8 pixels large."""
    raw = np.zeros((8400, 85))
    cell = 20 * 80 + 10
    raw[cell, :4] = [0.5, 0.5, np.log(2), 0.0]
    raw[cell, 4], raw[cell, 5 + 2] = 0.9, 0.9            # a car
    raw[100, 4], raw[100, 5 + 0] = 0.9, 0.9              # a person, must be ignored
    boxes = decode_output(raw, scale=0.4, min_score=0.35)
    assert boxes.shape == (1, 5)
    assert boxes[0] == pytest.approx([(84 - 8) / 0.4, (164 - 4) / 0.4, (84 + 8) / 0.4, (164 + 4) / 0.4, 0.81])


def test_image_is_shrunk_and_padded():
    tensor, scale = prepare(np.zeros((900, 1600, 3), dtype=np.uint8))
    assert tensor.shape == (1, 3, 640, 640) and scale == pytest.approx(0.4)
    assert tensor[0, 0, 359, 0] == 0 and tensor[0, 0, 360, 0] == 114


@pytest.mark.parametrize("speed_of_other, sees_it", [(-10.0, False), (0.0, True), (12.0, True)], ids=["oncoming", "standing", "same way"])
def test_oncoming_car_is_ignored_by_radar_and_camera(monkeypatch, tmp_path, speed_of_other, sees_it):
    """Both must ignore it. If only the radar did, the controller would think that the radar is blind."""
    from brakeguard.perception import fusion
    own, moments = 10.0, 12
    mount = dict(rotation=[1, 0, 0, 0], translation=[3.4, 0, 0.5])
    camera = dict(rotation=[0.5, -0.5, 0.5, -0.5], translation=[1.7, 0, 1.5], camera_intrinsic=INTRINSIC.tolist())
    poses = {str(k): dict(rotation=[1, 0, 0, 0], translation=[own * 0.08 * k, 0, 0]) for k in range(moments)}

    class Tables:
        dataroot = str(tmp_path)

        def get(self, table, token):
            return poses[token] if table == "ego_pose" else {"radar": mount, "camera": camera}[token]

    records = {c: [dict(timestamp=int(k * 80_000), ego_pose_token=str(k), calibrated_sensor_token=s, filename=str(k)) for k in range(moments)]
               for c, s in (("RADAR_FRONT", "radar"), ("CAM_FRONT", "camera"))}
    gap = lambda k: 40.0 - (own - speed_of_other) * 0.08 * k

    def cloud(path):
        points = np.zeros((18, 3))
        points[0], points[1], points[6] = gap(int(path.name)), [-0.3, 0, 0.3], speed_of_other - own
        return points
    boxes = []
    for k in range(moments):  # where the lower edge of the car is in the image
        ahead = gap(k) + 3.4 - 1.7
        row, half = INTRINSIC[1, 2] + INTRINSIC[1, 1] * 1.5 / ahead, INTRINSIC[0, 0] * 0.9 / ahead
        boxes.append([k, INTRINSIC[0, 2] - half, row - 2 * half, INTRINSIC[0, 2] + half, row, 0.9, 2])
    np.savez(tmp_path / "boxes.npz", times=np.arange(moments) * 0.08, boxes=np.array(boxes))
    monkeypatch.setattr(fusion, "_records", lambda nusc, scene, channel: records[channel])
    monkeypatch.setattr(fusion, "read_radar", cloud)

    class Signals:
        def at(self, now):
            return own, 0.0, 0.0
    run = fusion.run_scene(Tables(), {"name": "x"}, Signals(), tmp_path / "boxes.npz")
    seen = [np.isfinite(v[-1]) for v in (run.radar_gap, run.fused_gap, run.camera_gap)]
    assert seen == [sees_it] * 3
    assert run.camera_alone_gap[-1] == pytest.approx(gap(moments - 1), abs=0.5)
    without_rule = fusion.run_scene(Tables(), {"name": "x"}, Signals(), tmp_path / "boxes.npz", ignore_oncoming=False)
    assert np.isfinite(without_rule.fused_gap[-1])
