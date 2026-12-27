import re

import numpy as np
import pytest

from brakeguard.bench import faults
from brakeguard.bench.requirements import check_blind_radar, check_faults
from brakeguard.bench.replay import replay, run_frames
from brakeguard.bench.sensor_accuracy import blind_radar
from brakeguard.bench.simulate import load_scenarios, run
from brakeguard.can_io.codec import RADAR, decode, fault_names
from brakeguard.can_io.log import read_log, write_log
from brakeguard.config import PROJECT_ROOT
from brakeguard.data.lead_vehicle import LeadTrack
from brakeguard.perception.fusion import SensorRun

SETUP = load_scenarios()
STOPPED = next(s for s in SETUP["scenarios"] if s["ego_kmh"] == 50 and s["kind"] == "must_avoid")


def test_without_the_function_the_car_crashes():
    """If this fails, a passed scenario would prove nothing."""
    assert run(STOPPED, SETUP, enabled=False).impact_kmh == pytest.approx(50.0, abs=0.5)
    assert run(STOPPED, SETUP).avoided


def test_same_input_gives_same_output():
    assert run(STOPPED, SETUP).status == run(STOPPED, SETUP).status


def test_different_noise_changes_the_input():
    assert run(STOPPED, SETUP, seed=1).received != run(STOPPED, SETUP, seed=2).received


def test_log_replay_gives_identical_output(tmp_path):
    original = run(STOPPED, SETUP)
    write_log(tmp_path / "run.blf", original.received)
    frames = read_log(tmp_path / "run.blf")
    assert frames == original.received
    again = [(t, status) for t, _, status in run_frames(frames)]
    assert again[:len(original.status)] == original.status[:len(again)]


def test_all_lasting_faults_are_found():
    for row in check_faults(SETUP):
        assert row["passed"], row


def test_one_corrupt_message_does_not_stop_the_braking():
    glitch = faults.corrupt(RADAR, 4900, 4980)
    assert run(STOPPED, SETUP, fault=glitch).avoided


def test_frozen_radar_values_are_reported():
    result = run(STOPPED, SETUP, fault=faults.stuck_values(RADAR, 2000))
    reported = [t for t, f in result.status if "radar frozen" in fault_names(decode(f)["Faults"])]
    assert 2000 < reported[0] <= 2400


def test_blind_radar_is_reported_before_the_crash():
    """Nobody brakes here, but the driver knows about it more than 2 s before."""
    result = run(STOPPED, SETUP, fault=faults.always_no_target(RADAR, 2000))
    row = check_blind_radar(SETUP)
    assert not result.avoided and row["before_crash_s"] > 2.0
    assert decode(result.status[-1][1])["Mode"] == 0


def test_real_sensors_that_disagree_for_a_moment():
    """A healthy radar loses a car for 0.4 s: no report. A blind one is reported, once a car is close."""
    time = np.arange(0, 10, 0.08)
    far = np.where(time < 5, 80.0, 30.0)
    lost = np.where((time > 6) & (time < 6.4), np.nan, far)
    nothing = np.full_like(time, np.nan)
    run_ = SensorRun("x", time, np.full_like(time, 10.0), 0 * time, lost, 0 * time + np.sin(time), far + 2, lost, 0 * time)
    label = LeadTrack("x", time, run_.ego_speed, run_.ego_accel, far, 0 * time, np.zeros(len(time), int))
    row = blind_radar(run_, label)
    assert not row["false_report"] and 0.3 < row["longest_disagreement_s"] < 0.41
    assert row["vehicle_close_s"] == pytest.approx(5.04) and 5.5 < row["reported_s"] < 5.7
    empty = SensorRun("x", time, run_.ego_speed, 0 * time, nothing, nothing, nothing, nothing, nothing)
    assert blind_radar(empty, label)["reported_s"] is None    # the camera sees nothing either


def test_replay_reports_events(straight_road):
    result = replay(straight_road)
    assert [e.decision for e in result.events][:2] == ["WARN", "BRAKE"]
    assert result.distance_km > 0


def test_saved_results_are_the_same_on_every_computer():
    """Windows and Linux differ in the 15th digit, so results are saved with nine digits. If this fails: python scripts/run_bench.py"""
    text = (PROJECT_ROOT / "docs" / "results.json").read_text(encoding="utf-8")
    assert not re.findall(r"\d\.\d{10,}", text)
