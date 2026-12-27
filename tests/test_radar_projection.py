import numpy as np
import pytest

from brakeguard.perception.radar_projection import Pose, project

# Camera looks forward: its x is right, y is down, z is forward.
LOOK_FORWARD = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])
INTRINSIC = np.array([[1000.0, 0, 800], [0, 1000.0, 450], [0, 0, 1]])
CAMERA = Pose(LOOK_FORWARD, np.array([1.7, 0.0, 1.5]))
RADAR = Pose(np.eye(3), np.array([3.4, 0.0, 0.5]))
START = Pose(np.eye(3), np.array([100.0, 50.0, 0.0]))


def test_pixel_by_hand():
    # Point 20 m ahead and 1 m left of the radar: 21.7 m in front of the camera, 1 m below it.
    pixels, depth, visible = project(np.array([[20.0], [1.0], [0.0]]), RADAR, START, START, CAMERA, INTRINSIC)
    assert depth[0] == pytest.approx(21.7)
    assert pixels[:, 0] == pytest.approx([800 - 1000 / 21.7, 450 + 1000 / 21.7])
    assert visible[0]


def test_own_movement_changes_the_depth():
    moved = Pose(np.eye(3), START.position + [1.09, 0, 0])  # the largest shift we measured
    _, depth, _ = project(np.array([[20.0], [1.0], [0.0]]), RADAR, START, moved, CAMERA, INTRINSIC)
    assert depth[0] == pytest.approx(21.7 - 1.09)


def test_world_heading_does_not_matter():
    a = np.radians(70)
    turn = np.array([[np.cos(a), -np.sin(a), 0], [np.sin(a), np.cos(a), 0], [0, 0, 1]])
    points = np.array([[20.0, 40.0], [1.0, -3.0], [0.0, 0.0]])
    turned = Pose(turn, np.array([5.0, 6.0, 0.0]))
    one = project(points, RADAR, START, START, CAMERA, INTRINSIC)[0]
    two = project(points, RADAR, turned, turned, CAMERA, INTRINSIC)[0]
    assert np.allclose(one, two)


def test_points_behind_or_outside_are_not_visible():
    points = np.array([[-20.0, 5.0], [0.0, 30.0], [0.0, 0.0]])
    assert not project(points, RADAR, START, START, CAMERA, INTRINSIC)[2].any()
