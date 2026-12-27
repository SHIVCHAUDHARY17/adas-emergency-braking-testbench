"""How sure are the results? Ranges that contain the true value in about 95 of 100 cases.

Many what-if runs come from the same drive, only one second apart. They are not independent, so counting runs
would make the ranges much too small. Here whole scenes are drawn again and again (cluster bootstrap): a result
that depends on a few lucky scenes gets a wide range.
"""
import math
from collections.abc import Callable

import numpy as np

SHARE = 0.95


def _edge(outside: Callable[[float], bool], low: float, high: float) -> float:
    """The value between low and high where outside() changes from False to True."""
    for _ in range(100):
        middle = (low + high) / 2
        low, high = (low, middle) if outside(middle) else (middle, high)
    return (low + high) / 2


def _poisson_up_to(events: int, mean: float) -> float:
    return sum(math.exp(-mean) * mean ** k / math.factorial(k) for k in range(events + 1))


def _binomial_up_to(hits: int, tries: int, chance: float) -> float:
    return sum(math.comb(tries, k) * chance ** k * (1 - chance) ** (tries - k) for k in range(hits + 1))


def rare_events(events: int) -> tuple[float, float]:
    """How many events could we expect in a repetition? With 0 events only the upper end is open (about 3)."""
    if events == 0:
        return 0.0, -math.log(1 - SHARE)
    tail, top = (1 - SHARE) / 2, 10.0 * events + 20
    return (_edge(lambda m: 1 - _poisson_up_to(events - 1, m) > tail, 0.0, top),
            _edge(lambda m: _poisson_up_to(events, m) < tail, 0.0, top))


def share(hits: int, tries: int) -> tuple[float, float]:
    """Range of a share, for independent tries (Clopper-Pearson)."""
    tail = (1 - SHARE) / 2
    low = 0.0 if hits == 0 else _edge(lambda p: 1 - _binomial_up_to(hits - 1, tries, p) > tail, 0.0, 1.0)
    high = 1.0 if hits == tries else _edge(lambda p: _binomial_up_to(hits, tries, p) < tail, 0.0, 1.0)
    return low, high


def draw_again(scenes: int, result: Callable[[np.ndarray], float | np.ndarray], times: int = 10_000, seed: int = 0) -> np.ndarray:
    """result(how often each scene was drawn), for many random draws of the same number of scenes."""
    random = np.random.default_rng(seed)
    return np.array([result(random.multinomial(scenes, np.full(scenes, 1 / scenes))) for _ in range(times)])


def middle_range(values: np.ndarray) -> tuple[float, float]:
    tail = (1 - SHARE) / 2
    return tuple(float(v) for v in np.quantile(values, (tail, 1 - tail)))


class DrawnPrecision:
    """Average precision when some scenes count twice and others not at all. The points are sorted only once."""

    def __init__(self, score: np.ndarray, vehicle: np.ndarray, scene: np.ndarray):
        order = np.argsort(-score, kind="stable")
        self.scene, self.hit = scene[order], vehicle[order].astype(float)

    def __call__(self, drawn: np.ndarray) -> float:
        weight = drawn[self.scene].astype(float)
        hits = weight * self.hit
        precision = np.cumsum(hits) / np.maximum(np.cumsum(weight), 1e-9)
        return float((precision * hits).sum() / max(hits.sum(), 1e-9))
