"""Tests of the C controller through CAN frames only."""
import numpy as np
import pytest

from brakeguard.can_io.codec import CAMERA, EGO, RADAR, Sender, checksum, decode
from brakeguard.controller import Controller, Decision, Frame, checksum_in_c, needed_decel


class Bench:
    """Sends all three messages every 50 ms and steps the controller."""

    def __init__(self):
        self.controller = Controller()
        self.senders = {n: Sender(n) for n in (EGO, RADAR, CAMERA)}
        self.now = 1000

    def drive(self, seconds, speed=15.0, accel=0.0, gap=50.0, closing=0.0, valid=1, camera=1, skip=(), noise=1, grip=0):
        decision = status = None
        for _ in range(int(seconds * 20)):
            values = {EGO: dict(Speed=speed, Acceleration=accel, RoadGrip=grip),
                      RADAR: dict(Gap=gap + 0.02 * (self.now // 50 % 2) * noise, ClosingSpeed=closing, TargetValid=valid),
                      CAMERA: dict(VehicleAhead=camera)}
            for name, v in values.items():
                if name not in skip:
                    self.controller.receive(self.senders[name].frame(**v), self.now)
            decision, status = self.controller.step(self.now)
            self.now += 50
        return decision, decode(status)


def test_needed_deceleration_by_hand():
    # 10 m/s, 12 m gap, keep 1 m, 0.1 s delay: room = 12 - 1 - 1 = 10 m, 100 / 20 = 5 m/s2
    assert needed_decel(12.0, 10.0, 0.1, 1.0) == pytest.approx(5.0)
    assert needed_decel(12.0, -1.0, 0.1, 1.0) == 0.0
    assert needed_decel(1.5, 10.0, 0.1, 1.0) == pytest.approx(99.0)


def test_checksum_is_the_same_in_c_and_python():
    rng = np.random.default_rng(0)
    for _ in range(200):
        data = bytes(rng.integers(0, 256, 8).tolist())
        can_id = int(rng.integers(0, 0x800))
        assert checksum_in_c(can_id, data) == checksum(can_id, data)


def test_checksum_matches_published_check_value():
    # CRC-8 SAE J1850 of the text "123456789" is 0x4B. ID 0x3231 supplies "1" and "2".
    assert checksum(0x3231, b"3456789\0") == 0x4B


def test_no_decision_without_danger():
    decision, status = Bench().drive(2.0)
    assert decision == Decision.NONE
    assert status["Mode"] == 2 and status["Faults"] == 0


def test_warns_before_braking():
    bench = Bench()
    assert bench.drive(0.5, closing=15.0, gap=45.0)[0] == Decision.NONE
    assert bench.drive(0.5, closing=15.0, gap=33.0)[0] == Decision.WARN
    decision, status = bench.drive(0.5, closing=15.0, gap=20.0)
    assert decision == Decision.BRAKE
    assert status["BrakeRequest"] == pytest.approx(9.0)


def test_time_to_collision_in_status():
    # The controller steps in the same millisecond as the message arrives.
    assert Bench().drive(0.5, closing=5.0, gap=50.0)[1]["TimeToCollision"] == pytest.approx(10.0, abs=0.01)


def test_driver_who_brakes_enough_gets_no_warning():
    assert Bench().drive(0.5, speed=10, closing=10.0, gap=16.0, accel=-4.0)[0] == Decision.NONE
    assert Bench().drive(0.5, speed=10, closing=10.0, gap=16.0, accel=0.0)[0] == Decision.WARN


def test_no_braking_if_camera_sees_no_vehicle():
    assert Bench().drive(0.5, closing=15.0, gap=20.0, camera=0)[0] == Decision.WARN


def test_no_braking_without_camera_messages():
    bench = Bench()
    bench.drive(0.5)
    bench.drive(0.5, skip=(CAMERA,))  # longer than the camera timeout
    decision, status = bench.drive(0.5, closing=15.0, gap=20.0, skip=(CAMERA,))
    assert decision == Decision.WARN and status["Mode"] == 1


def test_camera_loss_does_not_release_a_running_brake():
    bench = Bench()
    assert bench.drive(0.5, closing=15.0, gap=20.0)[0] == Decision.BRAKE
    decision, status = bench.drive(1.0, closing=10.0, gap=10.0, skip=(CAMERA,))
    assert decision == Decision.BRAKE and status["Mode"] == 1


def test_one_bad_radar_value_does_not_brake():
    bench = Bench()
    bench.drive(0.5)
    assert bench.drive(0.05, closing=15.0, gap=10.0)[0] == Decision.NONE
    assert bench.drive(0.5)[0] == Decision.NONE


def test_radar_loss_while_braking_releases_the_brake():
    bench = Bench()
    assert bench.drive(0.5, closing=15.0, gap=20.0)[0] == Decision.BRAKE
    assert bench.drive(0.2, skip=(RADAR,))[0] == Decision.BRAKE  # short gap is bridged
    decision, status = bench.drive(0.5, skip=(RADAR,))
    assert decision == Decision.NONE and status["Mode"] == 0


def test_wrong_message_length_or_unknown_id_is_ignored():
    controller = Controller()
    good = Sender(EGO).frame(Speed=1, Acceleration=0, RoadGrip=0)
    assert controller.receive(good, 0)
    assert not controller.receive(Frame(good.can_id, good.data[:4]), 0)
    assert not controller.receive(Frame(0x123, good.data), 0)


def test_every_single_bit_flip_is_rejected():
    frame = Sender(RADAR).frame(Gap=20, ClosingSpeed=10, TargetValid=1)
    for bit in range(64):
        data = bytearray(frame.data)
        data[bit // 8] ^= 1 << (bit % 8)
        assert not Controller().receive(Frame(frame.can_id, bytes(data)), 0), f"bit {bit}"


def test_time_counter_overflow():
    """The 32-bit millisecond clock wraps after 49 days. Nothing may break."""
    bench = Bench()
    bench.now = 2**32 - 300

    class Wrapped(Controller):
        def receive(self, frame, now_ms):
            return super().receive(frame, now_ms % 2**32)

        def step(self, now_ms):
            return super().step(now_ms % 2**32)

    bench.controller = Wrapped()
    decision, status = bench.drive(1.0)
    assert decision == Decision.NONE and status["Mode"] == 2 and status["Faults"] == 0


def test_identical_radar_values_while_driving_mean_frozen():
    decision, status = Bench().drive(0.5, closing=15.0, gap=20.0, noise=0)
    assert status["Faults"] == 32 and status["Mode"] == 0


def test_identical_values_are_normal_when_standing_or_without_target():
    assert Bench().drive(2.0, speed=0.0, gap=5.0, noise=0)[1]["Faults"] == 0
    assert Bench().drive(2.0, gap=0.0, valid=0, noise=0)[1]["Faults"] == 0


def test_frozen_fault_ends_when_values_change_again():
    bench = Bench()
    assert bench.drive(0.5, noise=0)[1]["Mode"] == 0
    assert bench.drive(1.5)[1]["Mode"] == 2


def test_lost_message_does_not_delay_braking_after_a_warning():
    """The crash finder found this: two lost radar messages cost 0.23 s, or 3 m at 50 km/h."""
    bench = Bench()
    assert bench.drive(0.5, closing=15.0, gap=33.0)[0] == Decision.WARN  # needs braking from about 24 m
    # No radar message for 0.2 s, but 15 m/s * 0.2 s = 3 m closer: still too early.
    assert bench.drive(0.2, skip=(RADAR,))[0] == Decision.WARN
    assert bench.drive(0.05, closing=15.0, gap=25.0)[0] == Decision.WARN
    # The next message never comes. After 0.1 s we are at 23.5 m.
    assert bench.drive(0.15, skip=(RADAR,))[0] == Decision.BRAKE


def test_without_a_warning_two_messages_are_still_needed():
    bench = Bench()
    bench.drive(0.5)
    assert bench.drive(0.05, closing=15.0, gap=15.0)[0] == Decision.NONE
    assert bench.drive(0.15, skip=(RADAR,))[0] == Decision.NONE


def test_slippery_road_brakes_earlier():
    # 15 m/s, 50 m: needed 15^2 / (2 * (50 - 1 - 3.75)) = 2.5 m/s2. Dry limit 6, snow limit 6 * 3 / 9 = 2.
    assert Bench().drive(0.5, closing=15.0, gap=50.0)[0] == Decision.NONE
    assert Bench().drive(0.5, closing=15.0, gap=50.0, grip=3.0)[0] == Decision.BRAKE


def test_unknown_or_too_good_road_changes_nothing():
    for grip in (0.0, 9.0, 15.0, 25.5):
        assert Bench().drive(0.5, closing=15.0, gap=33.0, grip=grip)[0] == Decision.WARN
        assert Bench().drive(0.5, closing=15.0, gap=50.0, grip=grip)[0] == Decision.NONE


def test_every_version_is_built_with_the_same_rounding():
    """Without this option, some processors multiply and add in one step and the last digit differs."""
    from brakeguard.config import PROJECT_ROOT
    for name in ("src/brakeguard/controller.py", "src/brakeguard/learning/radar_net.py", "src/brakeguard/bench/mutation.py",
                 "scripts/build_fmu.py", "scripts/build_firmware.py", "scripts/build_web.py"):
        assert "-ffp-contract=off" in (PROJECT_ROOT / name).read_text(encoding="utf-8"), name
