"""Sorting the crashes that are left: a brush is not the same as a full crash."""
import pytest

from brakeguard.bench.remaining import is_brush, metres_after_recording, reason
from brakeguard.bench.what_if import Outcome, Road, simulate
from brakeguard.data.geometry import CAR_WIDTH_M, FRONT_M
from brakeguard.data.traffic import Traffic
from tests.test_what_if import SETUP, braking_driver


def crash_with(side: float):
    """A standing car, 2 m wide, moved to the side. Returns road, traffic and the run without the function."""
    made = braking_driver()
    made.objects[:, 3] = side
    road, traffic = Road(made.ego), Traffic(made)
    return road, traffic, simulate("test", road, traffic, 0.5, SETUP, enabled=False)


@pytest.mark.parametrize("overlap, brush", [(0.1, True), (0.25, True), (0.35, False), (1.0, False)])
@pytest.mark.parametrize("side", [-1, 1])
def test_brush_is_less_than_30_cm(overlap, brush, side):
    road, traffic, run = crash_with(side * (CAR_WIDTH_M / 2 + 1.0 - overlap))
    assert run.crash_s is not None
    assert is_brush(road, traffic, run) == brush


def crash(**values) -> Outcome:
    return Outcome("test", 0.0, 30.0, **(dict(crash_s=5.0, kind="ahead") | values))


@pytest.mark.parametrize("values, brush, expected", [
    (dict(kind="oncoming"), True, "oncoming"),
    (dict(seen_s=0.0), True, "brush"),
    (dict(seen_s=4.5, braked_s=4.6), False, "late"),
    (dict(seen_s=None), False, "late"),
    (dict(seen_s=1.0, warned_s=2.0, braked_s=4.5), False, "slower"),
    (dict(seen_s=1.0, warned_s=2.0), False, "other"),
    (dict(seen_s=1.0, braked_s=4.9), False, "other")])
def test_first_fitting_reason(values, brush, expected):
    run = crash(**values)
    assert reason(run, run, brush) == expected


def test_metres_after_the_last_recorded_position():
    """The real driver stopped, so the recorded road ends there. Our car drives on to the standing car."""
    made = braking_driver()
    made.objects[:, 2] = 52.0
    road, traffic = Road(made.ego), Traffic(made)
    run = simulate("test", road, traffic, 0.5, SETUP, enabled=False)
    crash_place, last_recorded = 52.0 - 2.0 - FRONT_M, made.ego[-1, 1]   # rear of the car, minus our front
    assert crash_place - last_recorded > 5
    assert metres_after_recording(road, traffic, run) == pytest.approx(crash_place - last_recorded, abs=0.6)
    run.crash_s = 1.0
    assert metres_after_recording(road, traffic, run) == 0.0
