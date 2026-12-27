"""The idea "follow turning cars". It must work as intended, otherwise the test on real scenes would say nothing."""
import numpy as np
import pytest

from brakeguard.bench.turning import COUNTS, add_up, one_scene
from brakeguard.bench.what_if import Road, run_scene, simulate
from brakeguard.data.traffic import Traffic, turn_rate
from brakeguard.tracking.crossing import crossing_target
from tests.test_what_if import SETUP, SIZE, braking_driver


def oncoming(forward: float, side: float, speed: float) -> np.ndarray:
    return np.array([[forward, side, np.pi, -speed, 0.0]])


def test_oncoming_car_that_turns_in_front_of_us():
    """It comes on the next lane and turns left with a radius of 6 m. Straight on, it would pass beside us."""
    car, speed = oncoming(25.0, 4.0, 5.0), 10.0
    assert crossing_target(speed, 0.0, car, SIZE) is None
    assert crossing_target(speed, 0.0, car, SIZE, turn=np.array([0.0])) is None
    driven, which = crossing_target(speed, 0.0, car, SIZE, turn=np.array([5.0 / 6.0]))
    assert which == 0 and 10 < driven < 22
    assert crossing_target(speed, 0.0, car, SIZE, turn=np.array([-5.0 / 6.0])) is None   # turns away from us


def test_unknown_turn_rate_means_straight_on():
    car = np.array([[20.0, -15.0, np.pi / 2, 0.0, 10.0]])
    assert crossing_target(10.0, 0.0, car, SIZE, turn=np.array([np.nan])) == crossing_target(10.0, 0.0, car, SIZE)


def test_turn_rate_uses_only_the_past():
    label_times = np.arange(0, 5.01, 0.5)
    yaw = np.where(label_times < 2.0, 0.0, 0.4 * (label_times - 2.0))
    t = np.array([1.0, 2.0, 2.5, 4.0])
    assert turn_rate(t, label_times, yaw) == pytest.approx([0.0, 0.0, 0.4, 0.4])
    over_the_border = np.angle(np.exp(1j * (3.0 + 0.4 * label_times)))
    assert turn_rate(t, label_times, over_the_border) == pytest.approx([0.4] * 4)


def turning_scene():
    """An oncoming car turns left through our lane, about when our car arrives there."""
    made, speed, radius, begin = braking_driver(), 6.0, 8.0, 2.0
    rows = []
    for k, t in enumerate(made.sample_times):
        angle = max(t - begin, 0.0) * speed / radius
        x = 42.0 - speed * min(t - begin, 0.0) - radius * np.sin(angle)
        rows.append([k, 0, x, 4.0 - radius * (1 - np.cos(angle)), np.pi + angle, 2.0, 4.0])
    made.objects = np.array(rows)
    return made


def test_a_turning_car_is_avoided_only_with_the_idea():
    made = turning_scene()
    runs = [without for without, _ in run_scene(made, SETUP)]
    result = one_scene((made, runs, SETUP))
    assert result["now"]["crashes"] == result["follow turns"]["crashes"] > 0
    assert result["follow turns"]["prevented"] > result["now"]["prevented"]


def test_the_function_itself_does_not_use_the_idea():
    made = turning_scene()
    road = Road(made.ego)
    normal, off = (simulate("test", road, t, 0.5, SETUP) for t in (Traffic(made), Traffic(made, follow_turns=False)))
    assert repr(normal) == repr(off)


def test_scenes_are_counted_not_only_runs():
    row = lambda now, new: {"now": dict.fromkeys(COUNTS, 0) | dict(prevented=now), "follow turns": dict.fromkeys(COUNTS, 0) | dict(prevented=new)}
    total = add_up([row(1, 9), row(2, 2), row(3, 1)])
    assert total["follow turns"]["prevented"] - total["now"]["prevented"] == 6
    assert (total["scenes"], total["scenes_better"], total["scenes_worse"]) == (3, 1, 1)
