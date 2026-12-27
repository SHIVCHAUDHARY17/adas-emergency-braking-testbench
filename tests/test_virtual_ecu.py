"""The control unit software: size, and the same answers as on the PC. The second part needs Renode."""
import importlib.util

import pytest

from brakeguard.bench.simulate import load_scenarios, run
from brakeguard.bench.virtual_ecu import by_id, find_renode, on_pc, run_on_chip, tuning_session
from brakeguard.controller import load_limits

pytestmark = pytest.mark.skipif(importlib.util.find_spec("ziglang") is None, reason="needs the ziglang package")
needs_renode = pytest.mark.skipif(find_renode() is None, reason="needs Renode")


@pytest.fixture(scope="module")
def elf():
    from scripts.build_firmware import build
    return build()


def test_program_fits_easily(elf):
    from scripts.run_virtual_ecu import program_size
    assert 1000 < program_size(elf) < 16 * 1024


@needs_renode
def test_chip_and_pc_send_the_same_messages(elf, tmp_path):
    setup = load_scenarios()
    scenario = next(s for s in setup["scenarios"] if s["gap_m"] == 12)
    frames = [(104_500 + 1000 * t, f) for t, f in run(scenario, setup).received]
    sent, text = run_on_chip(elf, frames, tmp_path, frames[-1][0] // 1000 + 50)
    chip = [f for _, f in sent if f.can_id == 0x300]
    assert len(chip) > 300 and chip == on_pc(frames, 10, len(chip))
    assert "BRAKE" in text
    # The comparison can fail: other limits give other answers.
    assert chip != on_pc(frames, 10, len(chip), load_limits(brake_threshold=7.0))


@needs_renode
def test_engineer_measures_and_tunes_on_the_chip(elf, tmp_path):
    """Every answer and every measured value is the same as on the PC. With the new limit, the car brakes."""
    frames, expected, duration = tuning_session()
    sent, text = run_on_chip(elf, frames, tmp_path, duration)
    for can_id, least in ((0x300, 100), (0x7F1, 100)):
        chip, pc = by_id([f for _, f in sent], can_id), by_id(expected, can_id)
        assert len(chip) >= least and abs(len(chip) - len(pc)) <= 2          # the end may cut off the last ones
        assert all(a == b for a, b in zip(chip, pc))
    assert "BRAKE" in text


@needs_renode
def test_watchdog_restarts_after_the_time_that_was_set(tmp_path):
    """50 ms, and 10 ms more until the first new message. A much shorter time means a wrong clock somewhere."""
    from scripts.run_virtual_ecu import watchdog
    result = watchdog(tmp_path)
    assert 55 < result["longest_silence_ms"] < 65
    assert result["text"][-1].endswith("restarts: 1")
