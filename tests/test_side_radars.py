"""Which radar sees a crossing vehicle?"""
import numpy as np
import pytest

from brakeguard.bench.side_radars import CHANNELS, Crossing, look, on_vehicle, shares, to_car
from brakeguard.data.label_tables import SceneLabels

MOUNTS = {"RADAR_FRONT": [3.4, 0.0, 0.0], "RADAR_FRONT_LEFT": [2.4, 0.8, np.pi / 2], "RADAR_FRONT_RIGHT": [2.4, -0.8, -np.pi / 2]}


def test_points_are_moved_into_the_view_of_the_car():
    assert to_car(np.array([[10.0, 1.0]]), MOUNTS["RADAR_FRONT"])[0] == pytest.approx([13.4, 1.0])
    assert to_car(np.array([[10.0, 1.0]]), MOUNTS["RADAR_FRONT_LEFT"])[0] == pytest.approx([1.4, 10.8])
    assert to_car(np.array([[10.0, 1.0]]), MOUNTS["RADAR_FRONT_RIGHT"])[0] == pytest.approx([3.4, -10.8])


def test_point_must_be_on_the_turned_vehicle():
    crossing = np.array([[20.0, 5.0, np.pi / 2]])  # 4 m long to the side, 2 m deep
    size = np.array([[2.0, 4.0]])
    assert on_vehicle(np.array([[20.0, 7.4]]), crossing, size)[0]
    assert not on_vehicle(np.array([[20.0, 7.6]]), crossing, size)[0]
    assert not on_vehicle(np.array([[21.6, 5.0]]), crossing, size)[0]
    assert not on_vehicle(np.empty((0, 2)), crossing, size)[0]
    assert not on_vehicle(np.array([[20.0, 7.4]]), np.full((1, 3), np.nan), size)[0]


def junction():
    """We drive 10 m/s. A car comes from the left at 10 m/s and would hit us 40 m ahead after about 4 s.
    The left radar sees it from the start, the front radar only in the last 2 seconds."""
    start = 1_500_000_000.0
    time = start + 0.08 * np.arange(44)
    ego = np.column_stack([time, 10 * (time - start), 0 * time, 0 * time])
    samples = start + 0.5 * np.arange(8)
    place = lambda t: (43.0, 39.5 - 10 * (t - start))
    objects = np.array([[k, 5, *place(t), -np.pi / 2, 2.0, 4.0] for k, t in enumerate(samples)])
    scene = SceneLabels("junction", samples, ego, objects, radar_x=3.4)
    clouds = {c: [] for c in CHANNELS}
    for t in time:
        x, y = place(t)[0] - 10 * (t - start), place(t)[1]
        far = np.array([[90.0, 90.0]])
        clouds["RADAR_FRONT"].append((t, np.array([[x - 3.4, y]]) if t - start > 1.5 else far))
        clouds["RADAR_FRONT_LEFT"].append((t + 0.01, np.array([[y - 0.8, -(x - 2.4)]])))
        clouds["RADAR_FRONT_RIGHT"].append((t + 0.02, far))
    return scene, clouds


def test_each_radar_is_credited_for_what_it_sees():
    scene, clouds = junction()
    result = look(scene, clouds, MOUNTS)
    early, late = result.time - scene.sample_times[0] < 1.4, result.time - scene.sample_times[0] > 1.6
    assert set(result.vehicle) == {5}
    assert not result.seen[early, 0].any() and result.seen[late, 0].all()
    assert result.seen[1:, 1].all() and not result.seen[:, 2].any()
    assert result.forward[0] == pytest.approx(43 - 3.41, abs=0.1) and result.aside[0] == pytest.approx(39.5, abs=0.1)
    first = result.time[result.contact][0] - scene.sample_times[0]
    assert first == pytest.approx((43 - 1 - 3.4) / 10 - 2.5, abs=0.2) and result.contact[-3:].all()  # it looks 2.5 s ahead


def test_a_sighting_is_forgotten():
    scene, clouds = junction()
    clouds["RADAR_FRONT_LEFT"] = [m for m in clouds["RADAR_FRONT_LEFT"] if m[0] - scene.sample_times[0] < 1.0]
    result = look(scene, clouds, MOUNTS)
    since = result.time - scene.sample_times[0]
    assert result.seen[(since > 0.1) & (since < 1.2), 1].all() and not result.seen[since > 1.3, 1].any()


def test_shares():
    seen = np.array([[1, 0, 0], [0, 1, 0], [0, 0, 0], [1, 1, 0]], dtype=bool)
    part = Crossing(np.zeros(4), np.array([1, 1, 2, 3]), np.zeros(4), np.array([5.0, -15.0, 25.0, -5.0]),
                    np.array([True, False, False, False]), seen)
    result = shares([part])
    assert result["all"] == dict(moments=4, vehicles=3, front=0.5, side=0.5, together=0.75)
    assert result["0-10 m beside us"]["front"] == 1.0 and result["contact expected"]["side"] == 0.0
