"""The simulated chip brakes the simulated car. Needs Renode and ziglang."""
import importlib.util

import pytest

from brakeguard.bench import faults
from brakeguard.bench.chip_in_the_loop import MOST_FRAMES, ChipController
from brakeguard.bench.simulate import load_scenarios, run
from brakeguard.bench.virtual_ecu import find_renode
from brakeguard.can_io.codec import RADAR, Sender, decode
from brakeguard.controller import Decision

pytestmark = pytest.mark.skipif(find_renode() is None or importlib.util.find_spec("ziglang") is None,
                                reason="needs Renode and ziglang")
SETUP = load_scenarios()
STOPPED = {"name": "short", "kind": "must_avoid", "ego_kmh": 40, "lead_kmh": 0, "gap_m": 35}


@pytest.fixture(scope="module")
def elf():
    from scripts.build_firmware import build
    return build()


def test_the_chip_stops_the_car(elf, tmp_path):
    with ChipController(elf, tmp_path) as chip:
        here = run(STOPPED, SETUP, controller=chip)
        assert chip.different_from_pc() == 0
    pc, without = run(STOPPED, SETUP), run(STOPPED, SETUP, enabled=False)
    assert without.impact_kmh == pytest.approx(40)
    assert here.avoided and here.first_warn_s < here.first_brake_s
    assert here.first_brake_s == pytest.approx(pc.first_brake_s, abs=0.021)  # at most two steps apart
    assert here.closest_m == pytest.approx(pc.closest_m, abs=0.3)
    assert "BRAKE" in chip.text


def test_broken_radar_changes_the_drive(elf, tmp_path):
    """With a silent radar the chip switches off, does not brake, and the car crashes. The answer really comes back."""
    with ChipController(elf, tmp_path) as chip:
        here = run(STOPPED, SETUP, fault=faults.silent(RADAR, 500), controller=chip)
        assert chip.different_from_pc() == 0
    assert here.first_brake_s is None and here.impact_kmh == pytest.approx(40)
    assert decode(here.status[-1][1])["Mode"] == 0


def test_wrong_use_is_refused(elf, tmp_path):
    with ChipController(elf, tmp_path) as chip:
        decision, _ = chip.step(0)
        assert decision == Decision.NONE
        with pytest.raises(ValueError, match="Step 1 is at 10 ms"):
            chip.step(30)
        for _ in range(MOST_FRAMES + 1):
            chip.receive(Sender(RADAR).frame(), 10)
        with pytest.raises(ValueError, match="at most"):
            chip.step(10)


def test_comparison_notices_other_limits(elf, tmp_path, monkeypatch):
    """The comparison can fail: a PC version with another brake limit gives other answers."""
    import brakeguard.bench.virtual_ecu as virtual_ecu
    from brakeguard.controller import Controller, load_limits
    with ChipController(elf, tmp_path) as chip:
        run(STOPPED, SETUP, controller=chip)
        monkeypatch.setattr(virtual_ecu, "Controller", lambda _=None: Controller(load_limits(brake_threshold=7.0)))
        assert chip.different_from_pc() > 0
