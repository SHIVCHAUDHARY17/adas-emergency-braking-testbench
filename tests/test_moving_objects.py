"""Real direction of a moving object from one radar, and the junction prediction made from it."""
import numpy as np
import pytest

from brakeguard.bench.radar_junction import Trust, compare_scene
from brakeguard.data.label_tables import SceneLabels
from brakeguard.tracking.moving_objects import MAX_MISSED_S, MovingObjects, groups

RADAR_X = 3.4


def seen_by_radar(place, velocity, car, own_yaw=0.0, noise=None):
    """One radar point: forward, left, and only the part of the speed that points towards or away from the radar."""
    c, s = np.cos(own_yaw), np.sin(own_yaw)
    radar = np.array([car[0] + c * RADAR_X, car[1] + s * RADAR_X])
    away = np.asarray(place, float) - radar + (0 if noise is None else noise)
    sight = away / np.linalg.norm(away)
    along = sight * (np.asarray(velocity) @ sight)
    turn = lambda v: [v[0] * c + v[1] * s, -v[0] * s + v[1] * c]
    return np.array([[*turn(away), *turn(along)]])


def follow(velocity, start, own_speed=0.0, own_turn=0.0, seconds=1.5, noise=0.0):
    tracker, rng = MovingObjects(), np.random.default_rng(0)
    x = y = yaw = 0.0
    for k in range(int(seconds / 0.08)):
        if k:
            x, y, yaw = (x + own_speed * 0.08 * np.cos(yaw + own_turn * 0.04), y + own_speed * 0.08 * np.sin(yaw + own_turn * 0.04),
                         yaw + own_turn * 0.08)
        place = np.array(start) + np.array(velocity) * 0.08 * k
        tracker.update(0.08 * k, seen_by_radar(place, velocity, (x, y), yaw, rng.normal(0, noise, 2)), own_speed, own_turn, RADAR_X)
    return tracker


def test_speed_across_the_line_of_sight_is_found():
    """The car crosses 20 m ahead. In the middle, the radar measures a speed of zero towards it."""
    [car] = follow((0.0, 8.0), (23.4, -12.0), noise=0.3).objects
    assert car.state[2:] == pytest.approx([0, 8], abs=0.8)
    assert car.speed_sigma < 1.5


@pytest.mark.parametrize("own_turn", [0.0, 0.3])
def test_our_own_movement_does_not_change_the_result(own_turn):
    [car] = follow((-2.0, 6.0), (35.0, -10.0), own_speed=8.0, own_turn=own_turn).objects
    assert car.state[2:] == pytest.approx([-2, 6], abs=0.5)


def test_new_object_is_not_trusted():
    tracker = MovingObjects()
    tracker.update(0.0, seen_by_radar((20, 5), (0, 8), (0, 0)), 0, 0, RADAR_X)
    assert tracker.objects[0].speed_sigma > 5
    assert len(tracker.around(1, 1.5)[0]) == 0 and len(tracker.around(1, 100.0)[0]) == 1


def test_view_from_the_turned_car():
    """After a left turn of 90 degrees, a car that drives north drives in our direction."""
    tracker = follow((0.0, 6.0), (0.0, 30.0), seconds=1.6, own_turn=np.pi / 2 / 1.52)
    objects, numbers = tracker.around(5, 1.5)
    assert len(numbers) == 1
    assert objects[0, 2] == pytest.approx(0, abs=0.1) and objects[0, 3] == pytest.approx(6, abs=0.5)


def test_lost_object_is_removed():
    tracker = follow((0.0, 8.0), (23.4, -12.0))
    tracker.update(1.5 + MAX_MISSED_S + 0.1, np.empty((0, 4)), 0, 0, RADAR_X)
    assert tracker.objects == []


def test_points_of_one_car_become_one_object():
    points = np.array([[20, 0, 5], [21, 1, 5.2], [20, 1, -5], [30, 0, 5]], dtype=float)
    assert len(groups(points)) == 3
    assert len(groups(np.empty((0, 3)))) == 0


def junction(speed_of_other=8.0, visible=True):
    """We drive 8 m/s. A car crosses from the right and would be at the same place after 4 s."""
    start = 1_500_000_000.0
    time = start + 0.08 * np.arange(44)
    ego = np.column_stack([time, 8 * (time - start), 0 * time, 0 * time])
    samples = start + 0.5 * np.arange(8)
    meet = np.array([8 * 4.0 + 3.4, 0.0])
    place = lambda t: meet + np.array([0.0, speed_of_other * (t - start - 4.0)])
    objects = np.array([[k, 3, *place(t), np.pi / 2, 1.9, 4.5] for k, t in enumerate(samples)])
    clouds = [seen_by_radar(place(t), (0, speed_of_other), (8 * (t - start), 0)) if visible else np.empty((0, 4)) for t in time]
    return SceneLabels("junction", samples, ego, objects, radar_x=RADAR_X), clouds


def test_radar_predicts_the_crossing_car_as_the_labels_do():
    result = compare_scene(*junction(), Trust())
    [(label, radar)] = result.dangerous.values()
    assert radar == pytest.approx(label, abs=0.3)
    assert result.alarms == 0 and result.real_alarms == 1
    assert result.warnings >= 1                 # nobody brakes in this recording
    assert result.km == pytest.approx(8 * 43 * 0.08 / 1000)


def test_a_car_that_the_radar_does_not_see_is_reported_as_missed():
    result = compare_scene(*junction(visible=False), Trust())
    assert list(result.dangerous.values())[0][1] is None and result.warnings == result.brakings == 0


def test_a_radar_object_without_a_labelled_vehicle_is_a_false_alarm():
    scene, clouds = junction()
    scene.objects[:, 2] += 60.0                 # the labelled vehicle is somewhere else
    result = compare_scene(scene, clouds, Trust())
    assert result.dangerous == {} and result.alarms == 1 and result.real_alarms == 0
