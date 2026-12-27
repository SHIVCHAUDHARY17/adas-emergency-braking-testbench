"""Exact limits of the C controller: one step below, on and above each limit.

Most of these tests exist because bugs put into the C code on purpose were not noticed
before (scripts/test_the_tests.py).
"""
import pytest

from brakeguard.can_io.codec import CAMERA, EGO, RADAR, STATUS, Sender, checksum, database, decode
from brakeguard.controller import Controller, Decision, Frame, load_limits, needed_decel

NONE, WARN, BRAKE = Decision.NONE, Decision.WARN, Decision.BRAKE

# With these limits every number below can be calculated by hand without rounding.
# Closing at 8 m/s: braking is needed from 11 m on, a warning from 19 m on:
# 8^2 / (2 * (11 - 1 - 8 * 0.25)) = 4 and 8^2 / (2 * (19 - 1 - 8 * 1.25)) = 4.
EXACT = dict(brake_threshold=4.0, max_brake=8.0, brake_delay_s=0.25, warn_lead_s=1.0, standstill_gap_m=1.0)


class Direct:
    """Sends single messages at exact times. No noise, no rhythm."""

    def __init__(self, camera=1, speed=20.0, accel=0.0, grip=0, start=1000, **limits):
        self.controller = Controller(load_limits(**(EXACT | limits)))
        self.senders = {n: Sender(n) for n in (EGO, RADAR, CAMERA)}
        self.now = start
        self.ego = dict(Speed=speed, Acceleration=accel, RoadGrip=grip)
        self.camera = camera

    def send(self, name, **values):
        return self.controller.receive(self.senders[name].frame(**values), self.now)

    def step(self):
        self.decision, self.frame = self.controller.step(self.now)
        self.status = decode(self.frame)
        return self.decision

    def radar(self, gap, closing, valid=1, wait=10, **ego):
        """10 ms later: one message of each kind, then one step."""
        self.now += wait
        self.ego |= ego
        self.send(EGO, **self.ego)
        self.send(CAMERA, VehicleAhead=self.camera)
        self.send(RADAR, Gap=gap, ClosingSpeed=closing, TargetValid=valid)
        return self.step()

    def wait(self, ms, *names):
        """Only the named messages arrive, then one step."""
        self.now += ms
        values = {EGO: self.ego, CAMERA: dict(VehicleAhead=self.camera)}
        for name in names:
            self.send(name, **values[name])
        return self.step()


# --- Formula and message content ------------------------------------------------------------

def test_formula_at_its_edges():
    assert needed_decel(1.0, 0.0, 0.0, 1.0) == 0.0            # not closing, even without any room
    assert needed_decel(3.0, 0.5, 0.0, 1.0) == pytest.approx(0.0625)
    assert needed_decel(1.0, 1.0, 0.0, 1.0) == 99.0           # no room left
    assert needed_decel(1.5, 1.0, 0.0, 1.0) == pytest.approx(1.0)
    assert needed_decel(1.001, 1.0, 0.0, 1.0) == 99.0         # result is limited


def test_same_content_under_another_id_is_rejected():
    data = Sender(RADAR).frame(Gap=20, ClosingSpeed=10, TargetValid=1).data
    ego_id = database().get_message_by_name(EGO).frame_id
    assert not Controller().receive(Frame(ego_id, data), 0)


def test_unused_checksum_bytes_do_not_matter():
    """The last byte is the checksum itself, so it must not be part of the calculation."""
    from brakeguard.controller import checksum_in_c
    assert checksum_in_c(0x200, bytes(7) + b"\x00") == checksum_in_c(0x200, bytes(7) + b"\xff")


def test_status_message_has_length_counter_and_checksum():
    car = Direct()
    frames = []
    for _ in range(18):
        car.radar(50.0, 0.0)
        frames.append(car.frame)
    assert {f.can_id for f in frames} == {database().get_message_by_name(STATUS).frame_id}
    assert car.controller._out.dlc == 8
    assert [f.data[6] for f in frames] == [i % 16 for i in range(18)]
    assert all(f.data[7] == checksum(f.can_id, f.data) for f in frames)


def test_brake_request_is_zero_unless_braking():
    car = Direct()
    assert car.radar(15.0, 8.0) == NONE and car.status["BrakeRequest"] == 0
    assert car.radar(15.0, 8.0) == WARN and car.status["BrakeRequest"] == 0
    car.radar(11.0, 8.0)
    assert car.decision == BRAKE and car.status["BrakeRequest"] == 8.0


# --- Counter, timeouts, frozen radar --------------------------------------------------------

@pytest.mark.parametrize("step, accepted", [(0, False), (1, True), (2, True), (3, True), (4, False), (15, False)])
def test_message_counter(step, accepted):
    controller, sender = Controller(), Sender(EGO)
    frames = [sender.frame(Speed=10, Acceleration=0, RoadGrip=0) for _ in range(20)]
    assert controller.receive(frames[2], 0)                   # the first counter can be anything
    assert controller.receive(frames[2 + step], 20) is accepted
    if step:
        assert controller.receive(frames[3 + step], 40)       # after a jump we follow the new counter


def test_first_message_sets_the_counter():
    controller, sender = Controller(), Sender(EGO)
    frames = [sender.frame(Speed=10, Acceleration=0, RoadGrip=0) for _ in range(16)]
    assert controller.receive(frames[9], 0)
    assert controller.receive(frames[10], 20)


@pytest.mark.parametrize("silent, limit, bit", [(RADAR, 250, 1), (CAMERA, 300, 2), (EGO, 100, 4)])
def test_timeout_starts_exactly_after_the_limit(silent, limit, bit):
    for extra in (0, 1):
        car = Direct()
        car.radar(50.0, 1.0)
        car.wait(limit + extra)
        assert bool(car.status["Faults"] & bit) == bool(extra)


@pytest.mark.parametrize("kind, bit", [("checksum", 8), ("counter", 16), ("frozen", 32)])
def test_fault_stays_visible_for_exactly_one_second(kind, bit):
    for extra in (0, 1):
        car = Direct()
        car.radar(50.0, 1.0)
        if kind == "checksum":
            bad = Sender(CAMERA).frame(VehicleAhead=1)
            car.controller.receive(Frame(bad.can_id, bad.data[:7] + b"\0"), car.now)
        elif kind == "counter":
            again = Sender(CAMERA).frame(VehicleAhead=1)      # counter 0 was already used
            car.controller.receive(again, car.now)
        else:
            for _ in range(4):
                car.radar(50.0, 1.0)
        car.wait(0)
        assert car.status["Faults"] == bit
        car.wait(1000 + extra)
        assert bool(car.status["Faults"] & bit) != bool(extra)


def test_no_fault_before_anything_happened():
    car = Direct(start=0)
    car.radar(50.0, 1.0)
    assert car.status["Faults"] == 0


def frozen(car):
    return bool(car.status["Faults"] & 32)


def test_fifth_identical_message_means_frozen():
    car = Direct()
    seen = []
    for _ in range(5):
        car.radar(50.0, 1.0)
        seen.append(frozen(car))
    assert seen == [False] * 4 + [True]


def test_long_freeze_stays_reported_and_ends_with_new_values():
    car = Direct()
    for _ in range(12):
        car.radar(50.0, 1.0)
    assert frozen(car)
    for i in range(4):
        car.radar(50.0 - i, 1.0, wait=30)
    car.wait(1000 - 120, EGO, CAMERA)
    assert frozen(car)
    car.wait(121, EGO, CAMERA)
    assert not frozen(car)


@pytest.mark.parametrize("changing", ["gap", "closing"])
def test_one_changing_value_is_enough_to_be_alive(changing):
    car = Direct()
    for i in range(12):
        car.radar(50.0 + (i % 2 if changing == "gap" else 0), 1.0 + (i % 2 if changing == "closing" else 0))
        assert not frozen(car)


@pytest.mark.parametrize("speed, expected", [(1.99, False), (2.0, True)])
def test_frozen_check_starts_at_the_minimum_speed(speed, expected):
    car = Direct(speed=speed)
    for _ in range(6):
        car.radar(50.0, 1.0)
    assert frozen(car) == expected


def test_lost_target_starts_the_frozen_count_again():
    car = Direct()
    for valid in (1, 1, 1, 1, 0, 1, 1, 1, 1):
        car.radar(50.0, 1.0, valid=valid)
        assert not frozen(car)
    car.radar(50.0, 1.0)
    assert frozen(car)


# --- Blind radar ----------------------------------------------------------------------------

def blind(car):
    return bool(car.status["Faults"] & 64)


def camera_only(car, distance, ms=50, times=1, valid=0, **ego):
    """The radar says "no target" while the camera reports a vehicle at this distance (0: none)."""
    for _ in range(times):
        car.now += ms
        car.ego |= ego
        car.send(EGO, **car.ego)
        car.send(RADAR, Gap=60 if valid else 0, ClosingSpeed=0, TargetValid=valid)
        car.send(CAMERA, VehicleAhead=0, Distance=distance)
        car.step()
    return blind(car)


def after_first(**settings):
    """The first camera message starts the clock."""
    car = Direct(**settings)
    assert not camera_only(car, 30)
    return car


def test_blind_radar_is_reported_after_exactly_half_a_second():
    car = after_first()
    assert not camera_only(car, 30, times=9)                  # 450 ms
    assert camera_only(car, 30)                               # 500 ms
    assert car.status["Mode"] == 0


def test_blind_radar_stays_reported_until_it_sees_something():
    car = after_first()
    assert camera_only(car, 30, times=10)
    assert camera_only(car, 0, times=200)                     # 10 s of empty road prove nothing
    assert not camera_only(car, 0, valid=1)
    assert car.status["Mode"] == 2
    assert not camera_only(car, 30, times=9)                  # the count starts again
    assert camera_only(car, 30)


@pytest.mark.parametrize("distance, expected", [(1, True), (50, True), (51, False), (0, False)])
def test_only_close_vehicles_count(distance, expected):
    assert camera_only(after_first(), distance, times=20) == expected


@pytest.mark.parametrize("speed, expected", [(1.99, False), (2.0, True)])
def test_blind_check_only_while_driving(speed, expected):
    assert camera_only(after_first(speed=speed), 30, times=20) == expected


def test_disagreement_is_forgotten_ten_times_slower():
    car = after_first()
    camera_only(car, 30, times=9)                             # 450 ms
    camera_only(car, 0, times=10)                             # minus 10 * 5 ms: 400 ms
    assert not camera_only(car, 30)
    assert camera_only(car, 30)
    car = after_first()
    camera_only(car, 30)                                      # 50 ms
    camera_only(car, 0, times=10)                             # exactly forgotten
    camera_only(car, 0, times=5)                              # never below zero
    assert not camera_only(car, 30, times=9)
    assert camera_only(car, 30)


def test_target_resets_the_disagreement():
    car = after_first()
    camera_only(car, 30, times=9)
    camera_only(car, 30, valid=1)
    assert not camera_only(car, 30, times=9)
    assert camera_only(car, 30)


@pytest.mark.parametrize("history", ["first message", "forgotten", "target seen"])
def test_the_count_starts_at_exactly_zero(history):
    car = after_first()
    if history == "forgotten":
        camera_only(car, 30, ms=10)
        camera_only(car, 0, times=10)
    elif history == "target seen":
        camera_only(car, 30, times=5)
        camera_only(car, 30, valid=1)
    camera_only(car, 30, times=9)
    assert not camera_only(car, 30, ms=49)                    # 499 ms
    assert camera_only(car, 30, ms=1)


def test_silent_radar_is_missing_but_not_blind():
    car = after_first()
    for _ in range(20):
        car.now += 50
        car.send(EGO, **car.ego)
        car.send(CAMERA, VehicleAhead=1, Distance=30)
        car.step()
    assert car.status["Faults"] == 1


@pytest.mark.parametrize("pause, expected", [(300, True), (301, False)])
def test_a_long_camera_pause_does_not_count(pause, expected):
    car = after_first()
    camera_only(car, 30, times=4)                             # 200 ms
    assert camera_only(car, 30, ms=pause) == expected


def test_first_camera_message_does_not_count_as_a_pause():
    car = Direct(start=250)
    camera_only(car, 30)                                      # 300 ms after switching on
    assert not camera_only(car, 30, times=4)
    assert not camera_only(car, 30, times=5)
    assert camera_only(car, 30)


# --- When to warn and when to brake ---------------------------------------------------------

@pytest.mark.parametrize("gap, expected", [(19.0, WARN), (19.01, NONE), (11.01, WARN), (11.0, BRAKE)])
def test_warning_and_braking_start_exactly_at_the_limit(gap, expected):
    car = Direct()
    car.radar(gap, 8.0)
    assert car.decision == NONE                               # one message is never enough
    assert car.radar(gap, 8.0) == expected


def test_steps_between_messages_do_not_vote():
    car = Direct()
    car.radar(5.0, 8.0)
    for _ in range(5):
        assert car.wait(1) == NONE


def test_harmless_message_resets_the_votes():
    for harmless in ((100.0, 8.0, 1), (5.0, 0.0, 1), (5.0, 8.0, 0)):
        car = Direct()
        assert car.radar(5.0, 8.0) == NONE
        assert car.radar(*harmless) == NONE
        assert car.radar(5.0, 8.0) == NONE
        assert car.radar(5.0, 8.0) == BRAKE
        blind = Direct(camera=0)
        blind.radar(5.0, 8.0)
        blind.radar(*harmless)
        assert blind.radar(5.0, 8.0) == NONE
        assert blind.radar(5.0, 8.0) == WARN


def test_invalid_target_is_never_used():
    car = Direct()
    for _ in range(4):
        assert car.radar(5.0, 8.0, valid=0) == NONE
    assert car.status["TimeToCollision"] == pytest.approx(655.35)


@pytest.mark.parametrize("speed, closing, expected", [
    (2.0, 1.0, BRAKE), (1.99, 1.0, NONE), (2.0, 0.99, NONE)])
def test_slow_driving_and_slow_approach_are_ignored(speed, closing, expected):
    car = Direct(speed=speed)
    car.radar(1.0, closing)
    assert car.radar(1.0, closing) == expected


@pytest.mark.parametrize("accel, expected", [
    (0.0, WARN), (-1.0, WARN), (-1.01, NONE), (-1.5, NONE)])
def test_gentle_braking_of_the_driver_is_enough_if_little_is_needed(accel, expected):
    # Closing at 3 m/s with 5.6 m: only 9 / (2 * 4.6) = 0.98 m/s2 needed now.
    car = Direct(accel=accel)
    car.radar(5.6, 3.0)
    assert car.radar(5.6, 3.0) == expected


@pytest.mark.parametrize("accel, expected", [(-3.99, WARN), (-4.0, NONE)])
def test_driver_must_brake_as_hard_as_needed(accel, expected):
    # Closing at 4 m/s with 3 m: 16 / (2 * 2) = 4 m/s2 needed. No camera, so no braking.
    car = Direct(accel=accel, camera=0)
    car.radar(3.0, 4.0)
    assert car.radar(3.0, 4.0) == expected


def test_we_brake_without_a_warning_if_the_driver_brakes_too_late():
    # 64 / (2 * 10) = 3.2 m/s2 needed now, the driver brakes with 3.5: no warning. With the brake
    # delay we would need 4 m/s2, so the system brakes itself.
    car = Direct(accel=-3.5)
    assert car.radar(11.0, 8.0) == NONE
    assert car.radar(11.0, 8.0) == BRAKE


def test_no_early_braking_without_a_warning():
    """The faster rule during a warning needs a warning."""
    car = Direct(accel=-3.5)
    car.radar(11.5, 8.0)
    assert car.radar(11.5, 8.0) == NONE
    assert car.radar(11.0, 8.0) == NONE
    assert car.radar(11.0, 8.0) == BRAKE


def test_warning_alone_does_not_brake_for_a_slow_target():
    car = Direct()
    car.radar(15.0, 8.0)
    assert car.radar(15.0, 8.0) == WARN
    assert car.radar(1.0, 0.5) == WARN                        # still the old warning, no braking


def test_warning_ends_after_the_hold_time():
    car = Direct()
    car.radar(15.0, 8.0)
    assert car.radar(15.0, 8.0) == WARN
    assert car.radar(100.0, 0.0, wait=100) == WARN            # votes are gone, the warning is held
    assert car.wait(99, EGO, CAMERA) == WARN
    assert car.wait(100, EGO, CAMERA) == WARN
    assert car.radar(100.0, 0.0, wait=200) == WARN            # 499 ms after the last vote
    assert car.wait(1, EGO, CAMERA) == NONE                   # 500 ms


def test_warning_stops_at_once_if_the_radar_is_lost():
    car = Direct()
    car.radar(15.0, 8.0)
    assert car.radar(15.0, 8.0) == WARN
    assert car.wait(251, EGO, CAMERA) == NONE and car.status["Mode"] == 0


# --- While braking --------------------------------------------------------------------------

def braking_car(**settings):
    car = Direct(**settings)
    car.radar(5.0, 8.0)
    assert car.radar(5.0, 8.0) == BRAKE
    return car


@pytest.mark.parametrize("gap, closing, speed, expected", [
    (5.0, 0.01, 20.0, BRAKE), (5.0, 0.0, 20.0, NONE), (5.0, -1.0, 20.0, NONE),
    (5.0, 8.0, 0.11, BRAKE), (5.0, 8.0, 0.1, NONE), (5.0, 8.0, 0.0, NONE)])
def test_braking_ends_when_the_danger_is_over(gap, closing, speed, expected):
    assert braking_car().radar(gap, closing, Speed=speed) == expected


def test_braking_ends_if_the_target_disappears():
    assert braking_car().radar(5.0, 8.0, valid=0) == NONE


@pytest.mark.parametrize("camera, expected", [(1, BRAKE), (0, WARN)])
def test_after_braking_two_new_messages_are_needed(camera, expected):
    car = braking_car()
    assert car.radar(5.0, 0.0) == NONE
    car.camera = camera
    assert car.radar(5.0, 8.0) == NONE
    assert car.radar(5.0, 8.0) == expected


# --- Slippery road --------------------------------------------------------------------------

@pytest.mark.parametrize("grip, gap, expected", [
    (4.0, 19.0, BRAKE), (4.0, 19.01, WARN),                   # half the grip, half the limit: 2 m/s2
    (0.5, 131.0, BRAKE), (0.5, 131.01, WARN),                 # 0.25 m/s2: 64 / (2 * 128)
    (8.0, 11.01, WARN), (0.0, 11.01, WARN)])
def test_road_grip_moves_the_limit_in_the_same_ratio(grip, gap, expected):
    car = Direct(grip=grip)
    car.radar(gap, 8.0)
    assert car.radar(gap, 8.0) == expected


# --- Time to collision ----------------------------------------------------------------------

@pytest.mark.parametrize("gap, closing, expected", [
    (20.0, 8.0, 2.5), (2.0, 0.03, 66.67), (1.0, 0.03, 33.33), (1.0, 0.02, 50.0),
    (1.0, 0.01, 655.35), (1.0, -1.0, 655.35), (654.0, 1.0, 654.0), (655.0, 1.0, 655.35), (0.0, 8.0, 0.0), (0.8, 8.0, 0.1)])
def test_time_to_collision(gap, closing, expected):
    car = Direct()
    car.radar(gap, closing)
    assert car.status["TimeToCollision"] == pytest.approx(expected, abs=0.001)


def test_distance_moves_along_between_messages():
    car = Direct()
    car.radar(20.0, 8.0)
    car.wait(100, EGO)
    assert car.status["TimeToCollision"] == pytest.approx(2.4)   # (20 - 0.8) / 8
    near = Direct()
    near.radar(1.0, 8.0)
    near.wait(200, EGO, CAMERA)
    assert near.status["TimeToCollision"] == 0                   # never negative


def test_no_time_to_collision_when_off():
    car = Direct()
    car.radar(20.0, 8.0)
    car.wait(251, EGO, CAMERA)
    assert car.status["TimeToCollision"] == pytest.approx(655.35)
