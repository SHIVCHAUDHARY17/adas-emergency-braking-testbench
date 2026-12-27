"""The ranges are compared with values from statistics tables, and the drawing with a case where the answer is known."""
import numpy as np
import pytest

from brakeguard.bench.certainty import DrawnPrecision, draw_again, middle_range, rare_events, share


@pytest.mark.parametrize("events, low, high", [(0, 0.0, 2.996), (1, 0.0253, 5.572), (2, 0.2422, 7.225), (10, 4.795, 18.39)])
def test_rare_events_like_in_the_tables(events, low, high):
    assert rare_events(events) == pytest.approx((low, high), rel=1e-3)


@pytest.mark.parametrize("hits, tries, low, high", [(20, 30, 0.4719, 0.8271), (0, 10, 0.0, 0.3085), (10, 10, 0.6915, 1.0), (5, 10, 0.1871, 0.8129)])
def test_share_like_in_the_tables(hits, tries, low, high):
    assert share(hits, tries) == pytest.approx((low, high), abs=2e-4)


def test_many_runs_from_one_scene_do_not_make_us_surer():
    """40 scenes, 10 runs each, and all runs of a scene end the same way. That is worth 40 answers, not 400."""
    crashes, good = np.full(40, 10), np.array([10] * 30 + [0] * 10)
    low, high = middle_range(draw_again(40, lambda n: (n * good).sum() / (n * crashes).sum()))
    honest, wrong = share(30, 40), share(300, 400)
    assert low == pytest.approx(honest[0], abs=0.04) and high == pytest.approx(honest[1], abs=0.04)
    assert high - low > 2.5 * (wrong[1] - wrong[0])


def test_same_seed_same_range():
    one, two = (draw_again(20, lambda n: float(n[0]), times=50) for _ in range(2))
    assert np.array_equal(one, two)


def test_drawn_precision_is_the_same_as_repeating_the_points():
    training = pytest.importorskip("torch") and pytest.importorskip("brakeguard.learning.training")
    random = np.random.default_rng(1)
    scene = np.repeat(np.arange(5), 40)
    vehicle = random.random(200) < 0.3
    score = random.random(200) + vehicle
    drawn = np.array([2, 0, 1, 1, 1])
    quick = DrawnPrecision(score, vehicle, scene)
    assert quick(np.ones(5, int)) == pytest.approx(training.average_precision(score, vehicle))
    again = np.concatenate([np.flatnonzero(scene == s) for s in range(5) for _ in range(drawn[s])])
    # A point that is drawn twice stands at two places in the list, so the values are only almost equal.
    assert quick(drawn) == pytest.approx(training.average_precision(score[again], vehicle[again]), abs=0.01)
