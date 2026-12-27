"""Searches for the smallest change that makes the function fail.

Two questions:
1. How far may each single thing go wrong before the car crashes? (one at a time)
2. Which small combination of problems already causes a crash? (all together)

For the second question we use an evolution strategy: try many random combinations, keep the
best quarter, move the search there, repeat. "Best" is a crash as close to normal as possible.
"""
import copy
from dataclasses import dataclass

import numpy as np
import yaml

from brakeguard.bench.simulate import run
from brakeguard.config import PROJECT_ROOT

REACH = 1.5  # search a little beyond "very bad"


def load_settings() -> dict:
    return yaml.safe_load((PROJECT_ROOT / "configs" / "crash_finder.yaml").read_text(encoding="utf-8"))


@dataclass
class Finder:
    setup: dict
    settings: dict
    limits: dict | None = None
    runs: int = 0

    @property
    def parameters(self) -> list[dict]:
        return self.settings["parameters"]

    def values(self, badness: np.ndarray) -> dict:
        """0 = normal, 1 = very bad, for each parameter."""
        found = {}
        for p, b in zip(self.parameters, badness):
            value = p["normal"] + b * (p["very_bad"] - p["normal"])
            if p["name"] == "lost_share":
                value = min(value, 0.98)
            found[p["name"]] = max(value, 0.05) if p["name"] in ("max_decel", "closing_scale") else max(value, 0.0)
        return found

    def outcome(self, badness: np.ndarray) -> tuple[float, float]:
        """Worst impact speed (km/h) and smallest distance (m) over a few random seeds."""
        changed = copy.deepcopy(self.setup)
        for p, value in zip(self.parameters, self.values(badness).values()):
            changed[p["group"]][p["name"]] = int(round(value)) if p["unit"] == "ms" else float(value)
        impact, closest = 0.0, np.inf
        for seed in range(1, self.settings["seeds"] + 1):
            result = run(self.settings["base"], changed, self.limits, seed=seed)
            self.runs += 1
            impact, closest = max(impact, result.impact_kmh), min(closest, result.closest_m)
            if impact > 0:
                break
        return impact, closest

    def fails(self, badness: np.ndarray) -> bool:
        return self.outcome(badness)[0] > 0

    def single_limit(self, index: int, steps: int = 15) -> float | None:
        """First badness that crashes when only this parameter changes. None if it never does."""
        one = np.eye(len(self.parameters))[index]
        grid = np.linspace(0, REACH, steps + 1)
        bad = next((b for b in grid if self.fails(one * b)), None)
        if bad is None or bad == 0.0:
            return bad
        low, high = bad - grid[1], bad
        for _ in range(6):
            middle = (low + high) / 2
            low, high = (low, middle) if self.fails(one * middle) else (middle, high)
        return high

    def smallest_combination(self, rounds: int = 30, group: int = 40, seed: int = 0) -> np.ndarray | None:
        """Combination of problems closest to normal that still crashes."""
        rng = np.random.default_rng(seed)
        n = len(self.parameters)
        centre, spread, best = np.full(n, 0.5), np.full(n, 0.35), None
        for _ in range(rounds):
            tries = np.clip(rng.normal(centre, spread, (group, n)), 0, REACH)
            if best is not None:
                tries[0] = best
            costs = []
            for x in tries:
                size = float(np.linalg.norm(x))
                if best is not None and size > np.linalg.norm(best) * 1.3:
                    costs.append(100 + size)  # far worse than what we have: no simulation needed
                    continue
                impact, closest = self.outcome(x)
                costs.append(size if impact > 0 else 10 + closest)
                if impact > 0 and (best is None or size < np.linalg.norm(best)):
                    best = x.copy()
            keep = tries[np.argsort(costs)[:group // 4]]
            centre, spread = keep.mean(axis=0), np.maximum(keep.std(axis=0), 0.02)
        return best if best is None else self.tidy(best)

    def tidy(self, badness: np.ndarray) -> np.ndarray:
        """Remove or reduce every problem that is not needed for the crash."""
        found = badness.copy()
        for i in np.argsort(found):
            without = found.copy()
            without[i] = 0.0
            if self.fails(without):
                found = without
                continue
            for _ in range(8):
                less = found.copy()
                less[i] *= 0.95
                if not self.fails(less):
                    break
                found = less
        return found


def report(setup: dict, limits: dict | None = None, seeds: int = 3) -> dict:
    finder = Finder(setup, load_settings(), limits)
    singles = []
    for i, p in enumerate(finder.parameters):
        limit = finder.single_limit(i)
        value = None if limit is None else finder.values(np.eye(len(finder.parameters))[i] * limit)[p["name"]]
        singles.append(dict(name=p["name"], text=p["text"], unit=p["unit"], normal=p["normal"], fails_at=value,
                            badness=limit))
    combinations = []
    for seed in range(seeds):
        found = finder.smallest_combination(seed=seed)
        if found is not None:
            impact, _ = finder.outcome(found)
            combinations.append(dict(size=float(np.linalg.norm(found)), impact_kmh=impact, badness=found.tolist(),
                                     values=finder.values(found)))
    combinations.sort(key=lambda c: c["size"])
    return dict(base=finder.settings["base"]["name"], runs=finder.runs, singles=singles, combinations=combinations)
