import numpy as np

from brakeguard.tracking.target_filter import TargetFilter


def test_filter_is_better_than_the_raw_values():
    rng = np.random.default_rng(3)
    target = TargetFilter(gap_sigma=0.25, closing_sigma=0.10, accel_sigma=1.0)
    raw, filtered = [], []
    for k in range(200):
        t = k * 0.077
        true_gap = 200 - 8.0 * t
        gap, closing = true_gap + rng.normal(0, 0.25), 8.0 + rng.normal(0, 0.10)
        raw.append(gap - true_gap)
        filtered.append(target.update(t, gap, closing)[0] - true_gap)
    assert np.std(filtered[20:]) < 0.6 * np.std(raw[20:])
    assert abs(np.mean(filtered[20:])) < 0.1


def test_wrong_speed_does_not_pull_the_distance_away():
    """The crash finder found this: with a speed 8 % too low, the distance was 1.3 m wrong."""
    rng = np.random.default_rng(0)
    errors = {}
    for drift in (0.0, 0.1):
        target, wrong = TargetFilter(0.25, 0.10, 4.0, drift), []
        for k in range(39):
            t = k * 0.077
            gap = 60 - 13.9 * t
            wrong.append(target.update(t, gap + rng.normal(0, 0.25), 13.9 * 0.92 + rng.normal(0, 0.10))[0] - gap)
        errors[drift] = np.mean(wrong[-10:])
    assert errors[0.0] > 1.0
    assert abs(errors[0.1]) < 0.35
