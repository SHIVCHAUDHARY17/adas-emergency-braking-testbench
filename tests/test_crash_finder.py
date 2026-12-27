import copy

import numpy as np
import pytest

from brakeguard.bench.crash_finder import Finder, load_settings
from brakeguard.bench.simulate import load_scenarios, run


@pytest.fixture(scope="module")
def finder():
    settings = load_settings() | {"seeds": 1}
    settings["parameters"] = [p for p in settings["parameters"] if p["name"] in ("max_decel", "brake_delay_ms")]
    return Finder(load_scenarios(), settings)


def test_normal_conditions_do_not_crash_and_very_bad_ones_do(finder):
    assert not finder.fails(np.zeros(2))
    assert finder.fails(np.ones(2))


def test_single_limit_is_the_border(finder):
    limit = finder.single_limit(0)
    assert finder.fails(np.array([limit, 0])) and not finder.fails(np.array([limit - 0.03, 0]))


def test_small_combination_is_smaller_than_each_single_problem(finder):
    found = finder.smallest_combination(rounds=8, group=16)
    assert finder.fails(found)
    assert np.linalg.norm(found) <= min(finder.single_limit(0), finder.single_limit(1)) + 0.02


def test_problems_change_the_simulation():
    setup = load_scenarios()
    scenario = load_settings()["base"]
    normal = run(scenario, setup).closest_m
    for name, value in (("gap_offset_m", 3.0), ("closing_scale", 0.9), ("lost_share", 0.3)):
        changed = copy.deepcopy(setup)
        changed["sensors"][name] = value
        assert run(scenario, changed).closest_m < normal, name
