import numpy as np
import pytest

from brakeguard.bench.simulate import load_scenarios
from brakeguard.bench.what_if import Road, kind_of, run_scene, simulate
from brakeguard.data.label_tables import PEOPLE_FROM
from brakeguard.data.traffic import Traffic, find_target, track_with_people
from brakeguard.data.geometry import FRONT_M, REAR_M, overlaps
from brakeguard.tracking.crossing import crossing_target, more_urgent
from tests.test_lead_vehicle import scene

SETUP = load_scenarios()


def braking_driver():
    """Really happened: the driver saw the stopped car 45 m ahead and stopped 5 m behind it."""
    made = scene([(45.0, 0.0, 0.0, 0.0)])
    t = np.arange(0, 9.01, 0.077)
    v = np.clip(10.0 - 1.4 * np.maximum(t - 0.5, 0), 0, None)
    x = np.concatenate([[0], np.cumsum(v[:-1] * np.diff(t))])
    made.ego = np.column_stack([t, x, np.zeros_like(t), np.zeros_like(t)])
    made.sample_times = np.arange(0, 9.51, 0.5)
    made.objects = np.array([[k, 0, 45.0, 0.0, 0.0, 2.0, 4.0] for k in range(len(made.sample_times))])
    return made


def test_boxes_that_touch():
    ahead = lambda gap, side=0.0, turned=0.0: np.array([[FRONT_M + gap + 2.0, side, turned, 0, 0]])
    size = np.array([[2.0, 4.0]])
    assert not overlaps(0, 0, 0, ahead(0.1), size)[0]
    assert overlaps(0, 0, 0, ahead(-0.1), size)[0]
    assert not overlaps(0, 0, 0, np.array([[1.0, 1.9, 0, 0, 0]]), size)[0]
    assert overlaps(0, 0, 0, np.array([[1.0, 1.8, 0, 0, 0]]), size)[0]
    behind = np.array([[-REAR_M - 2.1, 0, 0, 0, 0]])
    assert not overlaps(0, 0, 0, behind, size)[0]


def test_corner_of_a_turned_box_does_not_touch():
    # A box turned by 45 degrees beside our corner: its bounding box touches, the real box does not.
    turned = np.array([[FRONT_M + 2.0, 2.4, np.pi / 4, 0, 0]])
    assert not overlaps(0, 0, 0, turned, np.array([[2.0, 4.0]]))[0]


def test_unknown_positions_never_touch():
    assert not overlaps(0, 0, 0, np.full((1, 5), np.nan), np.array([[2.0, 4.0]]))[0]


def test_distracted_driver_crashes_and_the_function_prevents_it():
    pairs = run_scene(braking_driver(), SETUP)
    first_without, first_with = pairs[0]
    assert first_without.crash_s is not None and first_without.front
    assert first_without.impact_kmh == pytest.approx(36.0, abs=1.5)
    # 45 m to the middle of the car, minus half its length and our front: 39.6 m at 10 m/s, started 0.5 s in.
    assert first_without.crash_s == pytest.approx((45 - 2 - FRONT_M - 5) / 10, abs=0.15)
    assert first_with.crash_s is None
    assert first_with.warned_s < first_with.braked_s


def test_free_road_stays_quiet():
    for without, with_it in run_scene(scene([(60.0, 3.8, 10.0, 0.0)]), SETUP):
        assert without.crash_s is None and with_it.crash_s is None
        assert with_it.braked_s is None and with_it.warned_s is None


def test_road_follows_the_recording():
    t = np.arange(0, 5, 0.077)
    turn = 0.2
    ego = np.column_stack([t, 50 * np.sin(turn * t), 50 * (1 - np.cos(turn * t)), turn * t])
    road = Road(ego)
    assert road.curve(20.0) == pytest.approx(1 / 50, rel=0.02)
    x, y, yaw = road.at(25.0)
    assert (x, y, yaw) == pytest.approx((50 * np.sin(0.5), 50 * (1 - np.cos(0.5)), 0.5), abs=0.02)


SIZE = np.array([[2.0, 4.0]])


def from_the_right(forward, side, speed):
    return np.array([[forward, -side, np.pi / 2, 0.0, speed]])


def test_crossing_car_is_predicted():
    # Our front reaches the 20 m line after (20 - 1 - 3.41) / 10 = 1.6 s. The car needs 15 m at 10 m/s.
    driven, which = crossing_target(10.0, 0.0, from_the_right(20.0, 15.0, 10.0), SIZE)
    assert which == 0 and driven == pytest.approx(16.0, abs=1.01)


def test_crossing_car_that_passes_in_time_is_ignored():
    assert crossing_target(10.0, 0.0, from_the_right(20.0, 40.0, 10.0), SIZE) is None  # comes later than us
    assert crossing_target(10.0, 0.0, from_the_right(20.0, 2.0, 15.0), SIZE) is None   # already gone
    assert crossing_target(10.0, 0.0, from_the_right(20.0, 15.0, 0.0), SIZE) is None   # stands still
    same_way = np.array([[20.0, 0.0, 0.0, 5.0, 0.0]])
    assert crossing_target(10.0, 0.0, same_way, SIZE) is None                          # normal target search


def test_crossing_is_checked_along_our_curve():
    # We turn left on a 20 m circle. The car ahead crosses where we would be if we drove straight.
    car = from_the_right(24.0, 12.0, 6.0)
    assert crossing_target(10.0, 0.0, car, SIZE) is not None
    assert crossing_target(10.0, 1 / 12, car, SIZE) is None


def test_the_more_urgent_target_wins():
    assert more_urgent((50.0, 5.0), (12.0, 10.0)) == (12.0, 10.0)
    assert more_urgent(None, (12.0, 10.0)) == (12.0, 10.0)
    assert more_urgent((50.0, 5.0), None) == (50.0, 5.0)


def test_kind_of_crash():
    assert kind_of(0.1, 5.0) == "ahead" and kind_of(np.pi, 5.0) == "oncoming"
    assert kind_of(np.pi / 2, 5.0) == "crossing" and kind_of(np.pi / 2, 0.0) == "ahead"


def test_crash_at_a_junction_is_prevented_only_with_prediction():
    made = braking_driver()
    made.ego = made.ego.copy()
    times = made.sample_times
    # Crosses our road at 45 m and arrives there together with us, 4.4 s after the start.
    made.objects = np.array([[k, 0, 45.0, -10.0 * (4.4 - t), np.pi / 2, 2.0, 4.0] for k, t in enumerate(times)])
    results = {flag: run_scene(made, SETUP, crossing=flag) for flag in (False, True)}
    crashed = [i for i, (without, _) in enumerate(results[True]) if without.crash_s and without.kind == "crossing"]
    assert crashed
    assert all(results[True][i][1].crash_s is None for i in crashed)
    assert any(results[False][i][1].crash_s is not None for i in crashed)


def step_out(speed=1.4, start=-5.5, forward=45.0):
    """A person crosses the road while the real driver brakes in time."""
    made = braking_driver()
    made.objects = made.objects[:0]
    made.people = np.array([[k, PEOPLE_FROM, forward, start + speed * t, 0.0, 0.7, 0.7]
                            for k, t in enumerate(made.sample_times)])
    return made


def test_person_who_steps_onto_the_road():
    pairs = run_scene(step_out(), SETUP, people=True)
    hit = [(a, b) for a, b in pairs if a.crash_s is not None]
    assert hit and all(a.vehicle == PEOPLE_FROM for a, _ in hit)
    assert all(b.crash_s is None for _, b in hit)


def test_people_are_only_used_when_asked():
    assert run_scene(step_out(), SETUP) == []


def test_person_beside_the_road_is_no_reason_to_brake():
    for walking in (0.0, 0.2):
        for _, with_it in run_scene(step_out(speed=walking, start=-3.0), SETUP, people=True):
            assert with_it.braked_s is None and with_it.warned_s is None


def test_person_walking_towards_us_in_our_path_counts():
    made = step_out()
    made.people = np.array([[k, PEOPLE_FROM, 45.0 - 1.5 * t, 0.0, np.pi, 0.7, 0.7]
                            for k, t in enumerate(made.sample_times)])
    track = track_with_people(made)
    assert track.gap[5] == pytest.approx(45 - 1.5 * track.time[5] - 0.35 - FRONT_M - made.ego[5, 1], abs=0.15)
    assert track.closing[5] == pytest.approx(11.5, abs=0.3)


def test_person_drifting_into_our_path_is_predicted():
    """From scene-0501: a person walks along the road and slowly comes into our path."""
    drifting = np.array([[12.0, 2.3, 0.0, 1.4, -0.5]])
    size = np.array([[0.7, 0.7]])
    assert crossing_target(6.0, 0.0, drifting, size) is None               # a car would stay in its lane
    assert crossing_target(6.0, 0.0, drifting, size, np.array([True])) is not None
    straight = np.array([[12.0, 2.3, 0.0, 1.4, 0.0]])
    assert crossing_target(6.0, 0.0, straight, size, np.array([True])) is None


def test_bicycle_at_the_edge_of_our_path():
    """From scene-0026: we would only brush a parked bicycle. For a car this is no target, for a bicycle it is."""
    made = braking_driver()
    made.objects = np.array([[k, 0, 45.0, 1.25, 0.0, 0.9, 1.6] for k in range(len(made.sample_times))])
    assert np.isnan(track_with_people(made).gap[5])
    made.two_wheelers = np.array([0])
    assert track_with_people(made).gap[5] == pytest.approx(45 - 0.8 - FRONT_M - made.ego[5, 1], abs=0.1)


def test_quick_check_never_skips_a_target():
    """Random boxes and curves: with and without the quick check, the same target must be found."""
    rng = np.random.default_rng(5)
    made = braking_driver()
    n = len(made.sample_times)
    made.objects = np.array([[k, number, *rng.uniform([0, -25], [60, 25]), rng.uniform(-3, 3), 2.0, rng.uniform(1, 12)]
                             for number in range(40) for k in range(n)])
    traffic = Traffic(made)
    others, found = traffic.at(1.0), 0
    for curve in np.concatenate([[0.0, 5e-5], rng.uniform(-0.12, 0.12, 60)]):
        quick = find_target(traffic, others, 0.0, 0.0, 0.0, 10.0, float(curve), crossing=False)
        usual, traffic.reach = traffic.reach, np.full(len(traffic.reach), 1e3)
        assert quick == find_target(traffic, others, 0.0, 0.0, 0.0, 10.0, float(curve), crossing=False)
        traffic.reach = usual
        found += quick is not None
    assert found > 20


def test_recorded_run_is_the_same_run():
    """The page shows exactly the run that was counted, and the listener changes nothing."""
    from brakeguard.bench.replay_export import export
    scene = braking_driver()
    road, traffic = Road(scene.ego), Traffic(scene)
    page = export(scene, 0.5, SETUP)
    for enabled, shown in ((False, page["without"]), (True, page["with_it"])):
        counted = simulate(scene.name, road, traffic, 0.5, SETUP, enabled=enabled)
        assert (shown["crash"], shown["warned"], shown["braked"]) == (counted.crash_s, counted.warned_s, counted.braked_s)
        assert shown["path"][0] == [0.0, 0.0, 0.0]
    assert page["without"]["crash"] and page["with_it"]["crash"] is None
    assert page["with_it"]["path"][-1][0] < page["without"]["path"][-1][0]
    assert [o["hit"] for o in page["others"]] == [True] and len(page["others"][0]["at"]) == 1   # parked: one position
