"""Real radar without a camera: which object becomes the target?"""
import numpy as np
import pytest

from brakeguard.bench.radar_driving import Rules, Seen, choose_target, objects_in_path, objects_of
from brakeguard.data.lead_vehicle import lead_track
from brakeguard.learning.radar_net import WEIGHTS
from brakeguard.learning.radar_points import mark_scene
from brakeguard.perception.radar_tracks import usable_points
from tests.test_radar_net import made_up_scene


def gaps(measurements, rules, speed=10.0):
    return choose_target(measurements, np.full(len(measurements), speed), rules)[0].tolist()


SIGN, CAR = Seen(10.0, 10.0, 1, -2.0), Seen(20.0, 5.0, 2, 1.5)


def test_network_removes_what_is_no_vehicle():
    assert gaps([[SIGN, CAR]], Rules()) == [10]
    assert gaps([[SIGN, CAR]], Rules(network=True)) == [20]
    assert np.isnan(gaps([[SIGN], []], Rules(network=True))).all()


def test_oncoming_vehicle_is_ignored_but_not_a_slow_or_standing_one():
    oncoming, standing, slowly_back = Seen(5.0, 18.0, 3, 1.0), Seen(6.0, 10.0, 4, 1.0), Seen(7.0, 10.9, 5, 1.0)
    rules = Rules(ignore_oncoming=True)
    assert gaps([[oncoming, standing]], rules) == [6]
    assert gaps([[slowly_back]], rules) == [7]          # 0.9 m/s towards us: could be a wrong measurement
    assert np.isnan(gaps([[oncoming]], rules)[0])


def test_object_must_stay_in_our_path():
    seen = [[CAR], [CAR], [], [CAR], [CAR], [CAR], [CAR, Seen(5.0, 9.0, 7, 1.0)]]
    result = gaps(seen, Rules(steady=3))
    assert np.isnan(result[:5]).all()                   # the pause starts the counting again
    assert result[5:] == [20, 20]                       # the new nearer object does not count yet


def test_closing_speed_is_the_same_as_from_the_original_file():
    """The saved points have the speed over ground, the original file also the speed seen from the car."""
    rng, own = np.random.default_rng(0), 12.0
    x, y, along = rng.uniform(5, 80, 30), rng.uniform(-4, 4, 30), rng.uniform(-5, 15, 30)
    share = x**2 / (x**2 + y**2)
    cloud = np.zeros((18, 30))
    cloud[0], cloud[1], cloud[6], cloud[8] = x, y, (along - own) * share, along * share
    saved = np.column_stack([x, y, np.zeros(30), along * share, np.zeros(30), np.zeros(30)])
    objects, near = objects_of(saved, own)
    assert near.all() and objects == pytest.approx(usable_points(cloud), abs=1e-9)
    assert objects[:, 2] == pytest.approx(own - along)


def test_whole_way_from_points_to_target():
    """We follow a car 20 m ahead with the same speed. Posts stand beside the road, not in our path."""
    labels, clouds = made_up_scene()
    label = lead_track(labels)
    seen = objects_in_path(mark_scene(labels, clouds), label.ego_speed, labels.radar_x, np.zeros(WEIGHTS))
    gap, closing = choose_target(seen, label.ego_speed, Rules())
    assert np.isnan(gap[0])                             # a new object needs three measurements
    assert gap[5:] == pytest.approx(np.full(25, 20.0), abs=1.0)
    assert closing[5:] == pytest.approx(np.zeros(25), abs=0.3)
