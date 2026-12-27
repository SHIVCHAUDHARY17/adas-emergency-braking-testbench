"""XCP byte by byte, without any other tool. test_tuning.py uses real tools instead."""
import struct

import pytest

from brakeguard.calibration import ANSWER, LIMITS_AT, REQUEST, VALUES_AT, TunableController, key, limits, values
from brakeguard.can_io.codec import CAMERA, EGO, RADAR, Sender, camera_values, decode
from brakeguard.controller import Frame, load_limits, needed_decel

LIMITS, VALUES = {i.name: i for i in limits()}, {i.name: i for i in values()}
OK = "ff"


class Unit:
    def __init__(self, connect=True, unlock=False, page=0, **changed):
        self.c = TunableController(load_limits(**changed))
        self.senders = {n: Sender(n) for n in (EGO, RADAR, CAMERA)}
        self.now = 1000
        if connect:
            assert self.ask("ff00") == "ff05000808000101"
        if unlock:
            self.unlock()
        if page:
            assert self.ask("eb020001") == OK

    def ask(self, text):
        """Sends one request. Returns the answer without the zeros at its end, or None."""
        self.c.receive(Frame(REQUEST, bytes.fromhex(text)), self.now)
        found = self.c.answers()
        assert len(found) <= 1
        if not found:
            return None
        assert found[0].can_id == ANSWER and len(found[0].data) == 8
        data = found[0].data
        return data.rstrip(b"\0").hex() if data[0] == 0xFF else data[:2].hex() + ("" if not any(data[2:]) else "?")

    def unlock(self):
        self.now += 7
        seed = self.seed()
        assert self.ask("f704" + struct.pack("<I", key(seed)).hex()) == OK

    def seed(self):
        self.c.receive(Frame(REQUEST, bytes.fromhex("f80001")), self.now)
        data = self.c.answers()[0].data
        assert data[:2] == b"\xff\x04" and data[6:] == b"\0\0"
        return struct.unpack("<I", data[2:6])[0]

    def read(self, item):
        self.c.receive(Frame(REQUEST, bytes([0xF4, 4, 0, 0]) + struct.pack("<I", item.address)), self.now)
        data = self.c.answers()[0].data
        assert data[0] == 0xFF
        return struct.unpack(item.layout, data[1:5])[0]

    def write(self, name, value, layout=None):
        assert self.ask("f6000000" + struct.pack("<I", LIMITS[name].address).hex()) == OK
        return self.ask("f004" + struct.pack(layout or LIMITS[name].layout, value).hex())

    def drive(self, speed=0.0, gap=None, steps=1):
        """100 ms per step, with all sensor messages."""
        for _ in range(steps):
            for _ in range(2):
                self.now += 50
                self.gap_now = None if gap is None else gap + 0.02 * (self.now // 50 % 2)
                self.c.receive(self.senders[EGO].frame(Speed=speed, Acceleration=-0.5, RoadGrip=8.0), self.now)
                self.c.receive(self.senders[RADAR].frame(**({} if gap is None else dict(Gap=self.gap_now, ClosingSpeed=speed, TargetValid=1))), self.now)
                self.c.receive(self.senders[CAMERA].frame(**camera_values(gap)), self.now)
                self.decision, self.status = self.c.step(self.now)
        return int(self.decision)


# --- Connection -----------------------------------------------------------------------------

def test_nothing_happens_without_a_connection():
    u = Unit(connect=False)
    for text in ("fd", "f5040000", "fe", "20"):
        assert u.ask(text) is None
    assert u.ask("ff") == "ff05000808000101"
    assert u.ask("fd") == "ff0001"
    assert u.ask("fe") == OK
    assert u.ask("fd") is None


@pytest.mark.parametrize("frame", [Frame(0x7F2, b"\xff\0"), Frame(REQUEST, b"")])
def test_other_messages_are_ignored(frame):
    u = Unit(connect=False)
    u.c._lib.xcp_on_frame(u.c._xcp, _raw(frame), u.c._pointer, 0)
    assert u.c.answers() == []


def _raw(frame, length=None):
    import ctypes

    from brakeguard.controller import _Frame
    return ctypes.byref(_Frame(frame.can_id, len(frame.data) if length is None else length, (ctypes.c_uint8 * 8)(*frame.data)))


def test_impossible_length_is_ignored():
    u = Unit()
    u.c._lib.xcp_on_frame(u.c._xcp, _raw(Frame(REQUEST, b"\xfd"), 9), u.c._pointer, 0)
    assert u.c.answers() == []
    u.c._lib.xcp_on_frame(u.c._xcp, _raw(Frame(REQUEST, b"\xfd"), 8), u.c._pointer, 0)
    assert len(u.c.answers()) == 1


@pytest.mark.parametrize("request_text, answer", [
    ("fd", "ff0001"), ("fc", "fe00"), ("20", "fe20"), ("d8", "fe20"), ("d2", "fe20"), ("e4", "fe20"), ("fb", "fe20"),
    ("fa01", "ff0000000a"), ("fa00", "ff0000000a"), ("fa02", OK),
    ("f800", "fe22"), ("f80101", "fe22"), ("f80002", "fe22"), ("f70401020304", "fe29"),
    ("ea01", OK), ("ea02", OK), ("ea0101", "fe28"), ("ea03", "fe27"), ("ea00", "fe27"),
    ("eb000001", "fe27"), ("eb800001", "fe27"), ("eb020101", "fe28"), ("eb010101", "fe28"), ("eb820101", OK), ("eb020002", "fe26"), ("eb010001", "fe25"),
])
def test_every_simple_answer(request_text, answer):
    assert Unit().ask(request_text) == answer


def test_name_is_read_in_pieces():
    u = Unit()
    u.ask("fa01")
    assert u.ask("f507") == OK + b"brakegu".hex() and u.ask("f503") == OK + b"ard".hex()
    assert u.ask("f501") == "fe24"                            # nothing after the end


# --- Reading --------------------------------------------------------------------------------

def test_all_limits_and_only_them():
    u, wanted = Unit(), load_limits()
    assert {n: pytest.approx(u.read(i)) for n, i in LIMITS.items()} == wanted
    at = lambda a, n: u.ask("f4%02x0000" % n + struct.pack("<I", a).hex())
    assert at(LIMITS_AT - 1, 1) == "fe24" and at(LIMITS_AT + 63, 1)[:2] == OK and at(LIMITS_AT + 63, 2) == "fe24"
    assert at(LIMITS_AT + 64, 1) == "fe24" and at(LIMITS_AT + 57, 7)[:2] == OK and at(LIMITS_AT + 58, 7) == "fe24"
    assert at(VALUES_AT + 51, 1)[:2] == OK and at(VALUES_AT + 52, 1) == "fe24" and at(VALUES_AT - 1, 1) == "fe24"
    assert at(0, 4) == "fe24" and at(0xFFFFFFFF, 4) == "fe24"
    assert at(LIMITS_AT, 0) == "fe22" and at(LIMITS_AT, 8) == "fe22"


def test_upload_moves_on():
    u = Unit()
    u.ask("f6000000" + struct.pack("<I", LIMITS_AT).hex())
    data = b"".join(bytes.fromhex(u.ask("f504")[2:]).ljust(4, b"\0") for _ in range(16))
    assert struct.unpack("<8f8I", data)[0] == 6.0 and struct.unpack("<8f8I", data)[15] == 500


def test_measured_values_are_the_values_of_the_function():
    u = Unit()
    u.drive(10.0, 30.0, steps=3)
    status = decode(u.status)
    expected = dict(time_ms=u.now, speed=10.0, acceleration=-0.5, road_grip=8.0, gap=u.gap_now, closing_speed=10.0,
                    decision=status["Decision"], mode=2, faults=0, brake_request=0.0, disagree_ms=0, skipped=0,
                    needed_decel=needed_decel(u.gap_now, 10.0, 0.25, 1.0))
    assert {n: u.read(i) for n, i in VALUES.items()} == {n: pytest.approx(v, abs=1e-4) for n, v in expected.items()}
    assert u.drive(10.0, 5.0, steps=2) == 2
    assert u.read(VALUES["decision"]) == 2 and u.read(VALUES["brake_request"]) == pytest.approx(9.0)
    u.drive(0.0, None, steps=30)
    assert u.read(VALUES["needed_decel"]) == 0
    u.now += 600
    u.c.step(u.now)
    assert u.read(VALUES["faults"]) == 7 and u.read(VALUES["mode"]) == 0


def test_disagreement_can_be_measured():
    u = Unit()
    for _ in range(5):
        u.now += 50
        u.c.receive(u.senders[EGO].frame(Speed=10.0), u.now)
        u.c.receive(u.senders[RADAR].frame(), u.now)
        u.c.receive(u.senders[CAMERA].frame(VehicleAhead=0, Distance=20), u.now)
        u.c.step(u.now)
    assert u.read(VALUES["disagree_ms"]) == 200


# --- Unlocking ------------------------------------------------------------------------------

def test_unlocking():
    u = Unit()
    assert u.ask("f704" + "00000000") == "fe29"               # no seed yet
    a = u.seed()
    assert u.ask("f703" + struct.pack("<I", key(a)).hex()) == "fe25"
    assert u.ask("fd") is None                                # thrown out
    u.ask("ff")
    b = u.seed()
    assert a != b and u.ask("f704" + struct.pack("<I", key(b) ^ 1).hex()) == "fe25"
    u.ask("ff")
    c = u.seed()
    assert u.ask("f704" + struct.pack("<I", key(c)).hex()) == OK
    assert u.ask("fd") == OK                                  # nothing is locked now
    assert u.ask("f80001") == OK                              # seed length 0: already open
    assert u.ask("f704" + struct.pack("<I", key(c)).hex()) == "fe29"
    u.ask("ff")
    assert u.ask("fd") == "ff0001"                            # a new connection starts locked


def test_seed_and_key_calculated_by_hand():
    u = Unit()
    expected = (0x1D872B41 * 1664525 + 1013904223 + 1000) % 2**32
    assert u.seed() == expected
    assert key(expected) == (expected ^ 0x5AC3E10F) * 2654435761 % 2**32


def test_seed_depends_on_the_time():
    a, b = Unit(), Unit()
    b.now += 1
    assert a.seed() != b.seed()
    u = Unit()
    seeds = {u.seed() for _ in range(50)}
    assert len(seeds) == 50


def test_locked_again_after_disconnect():
    u = Unit(unlock=True)
    u.ask("fe")
    u.ask("ff")
    assert u.ask("fd") == "ff0001"


# --- Tuning ---------------------------------------------------------------------------------

def test_original_page_cannot_be_changed():
    u = Unit(unlock=True)
    assert u.write("brake_threshold", 5.0) == "fe23"
    assert u.ask("eb020001") == OK and u.ask("ea02") == "ff000001" and u.ask("ea01") == OK
    assert u.write("brake_threshold", 5.0) == OK
    assert u.read(LIMITS["brake_threshold"]) == 5.0
    assert u.ask("eb020000") == OK
    assert u.read(LIMITS["brake_threshold"]) == 6.0
    u.ask("eb020001")
    u.ask("fe")
    u.ask("ff")
    assert u.ask("ea02") == OK                                # a new tool starts at page 0
    u.ask("eb020001")
    assert u.read(LIMITS["brake_threshold"]) == 5.0           # the work is not lost


def test_only_whole_unlocked_values():
    u = Unit(page=1)
    assert u.write("brake_threshold", 5.0) == "fe25"
    u.unlock()
    u.ask("f6000000" + struct.pack("<I", LIMITS_AT + 2).hex())
    assert u.ask("f0040000a040") == "fe24"
    u.ask("f6000000" + struct.pack("<I", LIMITS_AT).hex())
    assert u.ask("f0020000") == "fe24" and u.ask("f0050000a04000") == "fe24"
    for address in (LIMITS_AT - 4, LIMITS_AT + 64, VALUES_AT, 0x3000):
        u.ask("f6000000" + struct.pack("<I", address).hex())
        assert u.ask("f0040000a040") == "fe23"
    assert {n: pytest.approx(u.read(i)) for n, i in LIMITS.items()} == load_limits()


def test_ranges_are_the_agreed_ones():
    """Written down a second time on purpose. The other tests ask the C code for its ranges."""
    assert [(i.low, i.high) for i in limits()] == [
        (3, 8.5), (3, 9.5), (0.05, 1), (0.3, 2.5), (0.5, 5), (1, 10), (0.3, 5), (10, 100),
        (1, 5), (3, 20), (100, 500), (100, 500), (40, 300), (100, 2000), (200, 5000), (250, 3000)]
    import ctypes
    a, b = ctypes.c_float(), ctypes.c_float()
    assert not Unit().c._lib.xcp_range(16, ctypes.byref(a), ctypes.byref(b))


def test_tool_page_and_function_page_are_independent():
    u = Unit(unlock=True)
    assert u.ask("eb010001") == OK and u.ask("ea01") == "ff000001" and u.ask("ea02") == OK
    assert u.ask("eb030001") == OK and u.ask("ea02") == "ff000001"


@pytest.mark.parametrize("name", LIMITS)
def test_range_of_every_limit(name):
    u, item = Unit(unlock=True, page=1), LIMITS[name]
    small = 1 if item.whole else 0.001
    for value, answer in ((item.low, OK), (item.high, OK), (item.low - small, "fe22"), (item.high + small, "fe22")):
        assert u.write(name, int(value) if item.whole else value) == answer, value
    assert u.read(item) == pytest.approx(item.high)
    others = {n: u.read(i) for n, i in LIMITS.items() if n != name}
    assert others == {n: pytest.approx(v) for n, v in load_limits().items() if n != name}


@pytest.mark.parametrize("value", [float("nan"), float("inf"), float("-inf"), -5.0])
def test_strange_numbers_are_refused(value):
    u = Unit(unlock=True, page=1)
    assert u.write("brake_threshold", value) == "fe22" and u.read(LIMITS["brake_threshold"]) == 6.0


def test_several_values_in_a_row():
    u = Unit(unlock=True, page=1)
    u.ask("f6000000" + struct.pack("<I", LIMITS_AT).hex())
    assert u.ask("f004" + struct.pack("<f", 5.0).hex()) == OK and u.ask("f004" + struct.pack("<f", 8.0).hex()) == OK
    assert u.read(LIMITS["brake_threshold"]) == 5.0 and u.read(LIMITS["max_brake"]) == 8.0


def tuned():
    u = Unit(unlock=True, page=1)
    u.drive(0.0)
    assert u.write("brake_threshold", 4.0) == OK and u.ask("eb010001") == OK and u.ask("ea01") == "ff000001"
    return u


def test_function_uses_the_new_limit():
    # 15 m/s and 26 m: needs 5.3 m/s2. Road grip 8 of 9 makes the limit 6 * 8 / 9 = 5.33.
    assert Unit().drive(15.0, 26.0, steps=3) == 1
    u = tuned()
    assert u.drive(15.0, 26.0, steps=3) == 2
    u.drive(0.0, None, steps=8)
    assert u.ask("eb010000") == OK
    assert u.drive(15.0, 26.0, steps=3) == 1


def test_no_change_while_driving_or_braking():
    u = tuned()
    for speed, allowed in ((0.11, False), (0.1, True), (5.0, False)):
        u.drive(speed)
        assert (u.write("brake_threshold", 4.5) == OK) == allowed, speed
        assert (u.ask("eb010000") == OK) == allowed
        assert u.ask("eb020001") == OK                        # looking is always allowed
        u.drive(0.0)
        assert u.ask("eb010001") == OK


def test_no_change_during_a_warning():
    u = tuned()
    assert u.drive(15.0, 40.0, steps=2) == 1
    u.now += 10
    u.c.receive(u.senders[EGO].frame(Speed=0.0), u.now)       # stands, but the warning is still on
    u.c.step(u.now)
    assert u.write("brake_threshold", 5.0) == "fe24" and u.ask("eb010000") == "fe24"


def test_values_must_fit_together():
    u = Unit(unlock=True, page=1)
    u.drive(0.0)
    assert u.write("max_brake", 6.49) == OK                   # the function does not use this page yet
    assert u.ask("eb010001") == "fe26" and u.ask("ea01") == OK
    assert u.write("max_brake", 6.5) == OK and u.ask("eb010001") == OK
    assert u.write("max_brake", 6.4) == "fe24" and u.read(LIMITS["max_brake"]) == 6.5
    assert u.write("brake_threshold", 5.5) == OK and u.write("max_brake", 6.0) == OK


def test_live_change_reaches_the_function():
    u = tuned()
    assert u.write("brake_threshold", 5.5) == OK
    assert u.drive(15.0, 26.0, steps=3) == 2                  # 5.5 * 8 / 9 = 4.9
    u.drive(0.0, None, steps=8)
    assert u.write("brake_threshold", 8.0) == OK
    assert u.drive(15.0, 26.0, steps=3) == 1


# --- Measuring ------------------------------------------------------------------------------

def set_up(u, parts, number=0, prescaler=1, lists=1):
    """parts: names of the values in each message."""
    if number == 0:
        assert u.ask("d6") == OK and u.ask("d500%02x" % lists) == OK
    assert u.ask("d400%02x00%02x" % (number, len(parts))) == OK
    for k, names in enumerate(parts):
        assert u.ask("d300%02x00%02x%02x" % (number, k, len(names))) == OK
    for k, names in enumerate(parts):
        assert u.ask("e200%02x00%02x00" % (number, k)) == OK
        for name, size in names:
            assert u.ask("e1ff%02x00" % size + struct.pack("<I", VALUES[name].address).hex()) == OK
    assert u.ask("e000%02x000000%02x00" % (number, prescaler)) == OK


def sample(u, steps=1, speed=10.0):
    """10 ms per step. Returns the messages of each step."""
    found = []
    for _ in range(steps):
        u.now += 10
        u.c.receive(u.senders[EGO].frame(Speed=speed), u.now)
        u.c.step(u.now)
        messages = u.c.answers()
        assert all(f.can_id == ANSWER for f in messages)
        found.append([f.data.hex() for f in messages])
    return found


def test_abilities():
    u = Unit()
    assert u.ask("da") == "ff03020001" and u.ask("d9") == "ff010401"
    assert u.ask("d70000") == "ff0402000a06" and u.ask("d7000100") == "fe22"


def test_one_list_from_start_to_stop():
    u = Unit()
    set_up(u, [[("speed", 4), ("mode", 1)], [("time_ms", 2)]])
    assert sample(u) == [[]]                                  # not started yet
    assert u.ask("de010000") == OK and u.ask("fd") == "ff4001"
    speed = struct.pack("<f", 10.0).hex()
    first, second = sample(u, 2)
    assert first[0] == "00" + speed + "00" and first[1] == "01" + struct.pack("<H", u.now - 10).hex()
    assert second[1] == "01" + struct.pack("<H", u.now).hex()
    assert u.ask("de000000") == OK and u.ask("fd") == "ff0001"
    assert sample(u, 3) == [[], [], []]


def test_prescaler():
    u = Unit()
    set_up(u, [[("speed", 4)]], prescaler=3)
    u.ask("de010000")
    assert [len(x) for x in sample(u, 7)] == [1, 0, 0, 1, 0, 0, 1]
    assert u.ask("e0000000000000") == "fe11"
    u.ask("dd00")
    assert u.ask("e0000000000000") == "fe22"


def test_two_lists_start_together():
    u = Unit()
    set_up(u, [[("speed", 4)], [("gap", 4)]], lists=2)
    set_up(u, [[("mode", 1)]], number=1, prescaler=2)
    assert u.ask("de020000") == OK and u.ask("de020100") == "ff02"
    assert sample(u) == [[]]
    assert u.ask("dd01") == OK
    assert [[m[:2] for m in x] for x in sample(u, 4)] == [["00", "01", "02"], ["00", "01"], ["00", "01", "02"], ["00", "01"]]
    u.ask("de020100")
    assert u.ask("dd02") == OK                                # stops only the selected one
    assert [[m[:2] for m in x] for x in sample(u, 2)] == [["00", "01"], ["00", "01"]]
    assert u.ask("dd01") == OK                                # the selection is used up
    assert [len(x) for x in sample(u, 2)] == [2, 2]
    assert u.ask("dd00") == OK and sample(u) == [[]]
    assert u.ask("dd03") == "fe27"


def test_slow_bus_never_mixes_two_samples():
    u = Unit()
    set_up(u, [[("time_ms", 4)], [("time_ms", 4)]])
    u.ask("de010000")
    from ctypes import byref

    from brakeguard.controller import _Frame
    out, seen = _Frame(), []
    for _ in range(9):                                        # only one message per step fits
        u.now += 10
        u.c.step(u.now)
        if u.c._lib.xcp_poll(u.c._xcp, byref(out)):
            seen.append((out.data[0], struct.unpack("<I", bytes(out.data[1:5]))[0], out.dlc))
    assert [s[0] for s in seen] == [0, 1, 0, 1, 0, 1, 0, 1, 0] and all(s[2] == 5 for s in seen)
    assert all(a[1] == b[1] for a, b in zip(seen[::2], seen[1::2]))
    u.ask("dd00")
    u.c.step(u.now)
    assert u.read(VALUES["skipped"]) == 4                     # every second sample, and it is reported


def test_answers_come_before_measured_values():
    u = Unit()
    set_up(u, [[("speed", 4)]])
    u.ask("de010000")
    u.now += 10
    u.c.step(u.now)
    u.c.receive(Frame(REQUEST, b"\xfd"), u.now)
    assert [f.data[0] for f in u.c.answers()] == [0xFF, 0x00]


def test_stopping_removes_waiting_messages():
    for stop in ("de000000", "dd00", "fe", "ff"):
        u = Unit()
        set_up(u, [[("speed", 4)], [("gap", 4)]])
        u.ask("de010000")
        u.now += 10
        u.c.step(u.now)
        u.c.receive(Frame(REQUEST, bytes.fromhex(stop)), u.now)
        assert [f.data[0] for f in u.c.answers()] == [0xFF], stop
        assert sample(u) == [[]]


def test_wrong_set_up_is_refused():
    u = Unit()
    assert u.ask("d5000300") == "fe30" or u.ask("d50003") == "fe30"
    assert u.ask("d40000000100") == "fe22"                    # no list yet
    assert u.ask("d50002") == OK and u.ask("d50001") == "fe29"
    assert u.ask("d400020001") == "fe22"
    assert u.ask("d400000009") == "fe30"
    assert u.ask("d400000008") == OK and u.ask("d400000001") == "fe29"
    assert u.ask("d400010001") == "fe30"                      # all 8 are used
    assert u.ask("d30000000801") == "fe22" and u.ask("d30002000001") == "fe22"
    assert u.ask("d30000000000") == "fe30" and u.ask("d30000000008") == "fe30"
    assert u.ask("d30000000007") == OK
    assert u.ask("e1ff0400" + struct.pack("<I", VALUES_AT).hex()) == "fe29"      # no place chosen
    assert u.ask("e20000000007") == "fe22" and u.ask("e20000000800") == "fe22" and u.ask("e20002000000") == "fe22"
    assert u.ask("e20000000100") == "fe22"                    # this message has no pieces yet
    assert u.ask("e1ff0400" + struct.pack("<I", VALUES_AT).hex()) == "fe29"
    assert u.ask("e20000000000") == OK
    entry = lambda size, address, bit=0xFF: u.ask("e1%02x%02x00" % (bit, size) + struct.pack("<I", address).hex())
    assert entry(4, VALUES_AT, bit=0) == "fe22" and entry(0, VALUES_AT) == "fe22" and entry(5, VALUES_AT) == "fe22"
    assert entry(4, LIMITS_AT) == "fe24" and entry(4, VALUES_AT + 49) == "fe24" and entry(4, 0x3000) == "fe24"
    assert entry(4, VALUES_AT + 48) == OK and entry(4, VALUES_AT) == "fe2a" and entry(3, VALUES_AT) == OK
    assert entry(1, VALUES_AT) == "fe2a"
    assert u.ask("de010000") == "fe2a"                        # not complete
    assert u.ask("de030000") == "fe27" and u.ask("de010200") == "fe22"
    for mode in ("01", "02", "10", "20"):
        assert u.ask(f"e0{mode}0000000001") == "fe27"
    assert u.ask("e0000200000001") == "fe22" and u.ask("e0000000010001") == "fe22"
    assert u.ask("e300000000") == OK and u.ask("e30002") == "fe22"


def test_seven_small_pieces_and_replacing_one():
    u = Unit()
    set_up(u, [[(n, 1) for n in ("decision", "mode", "faults", "time_ms", "decision", "mode", "faults")]])
    assert u.ask("e1ff0100" + struct.pack("<I", VALUES_AT).hex()) == "fe29"      # full
    assert u.ask("e20000000006") == OK
    assert u.ask("e1ff0100" + struct.pack("<I", VALUES["time_ms"].address).hex()) == OK
    u.ask("de010000")
    data = bytes.fromhex(sample(u)[0][0])
    assert len(data) == 8 and data[4] == data[7] == u.now % 256


def test_incomplete_lists_do_not_start():
    u = Unit()
    u.ask("d6")
    u.ask("d50002")
    assert u.ask("de010000") == "fe2a" and u.ask("de020000") == "fe2a"           # no messages
    u.ask("d400000002")
    u.ask("d30000000001")
    u.ask("e20000000000")
    u.ask("e1ff0400" + struct.pack("<I", VALUES_AT).hex())
    assert u.ask("de010000") == "fe2a"                        # the second message has no pieces
    assert u.ask("de000000") == OK                            # stopping is always possible
    u.ask("d30000000101")
    assert u.ask("de010000") == "fe2a"
    u.ask("e20000000100")
    u.ask("e1ff0400" + struct.pack("<I", VALUES_AT).hex())
    assert u.ask("de010000") == OK
    for text in ("d6", "d50001", "d400010001", "d30000000001", "e20000000000", "e3000000", "e1ff0400" + "00200000"):
        assert u.ask(text) == "fe11", text                    # not while it is running
    assert u.ask("da")[:2] == OK and u.ask("d9")[:2] == OK and u.ask("d70000")[:2] == OK
    u.ask("dd00")
    assert u.ask("e3000000") == OK
    assert u.ask("de010000") == "fe2a"                        # cleared


def test_measuring_does_not_change_the_decisions():
    plain, watched = Unit(), Unit(unlock=True)
    set_up(watched, [[("speed", 4)], [("gap", 4)], [("needed_decel", 4)]])
    watched.ask("de010000")
    watched.now = plain.now
    for speed, gap in ((0, None), (15, 60), (15, 33), (15, 26), (15, 20), (10, 10), (0, None)):
        for _ in range(4):
            assert plain.drive(speed, gap) == watched.drive(speed, gap)
            assert plain.status == watched.status


def test_every_first_byte_with_strange_content():
    """No request may crash, change the limits of the function, or start more than one answer."""
    u = Unit(unlock=True, page=1)
    for first in range(256):
        if first == 0xEB:
            continue
        for rest in (b"", b"\xff" * 7, b"\0" * 7, bytes(range(1, 8)), b"\x01\x00\x01\x00\x00\x20\x00"):
            u.c.receive(Frame(REQUEST, bytes([first]) + rest), u.now)
            assert len(u.c.answers()) <= 1
            u.c.step(u.now)
            u.c.answers()
    u.ask("ff")
    assert u.ask("eb020000") == OK
    assert {n: pytest.approx(u.read(i)) for n, i in LIMITS.items()} == load_limits() and u.ask("ea01") == OK


def test_new_connection_forgets_the_old_set_up():
    u = Unit()
    set_up(u, [[("speed", 4)], [("gap", 4)]])
    u.ask("e20000000000")                                     # a place is chosen
    u.ask("ff")
    assert u.ask("e1ff0400" + "00200000") == "fe29" and u.ask("d400000001") == "fe22"
    assert u.ask("d50001") == OK and u.ask("d400000001") == OK
    assert u.ask("de010000") == "fe2a"                        # the old pieces are gone


def test_second_list_alone():
    u = Unit()
    set_up(u, [[("speed", 4)]], lists=2)
    set_up(u, [[("mode", 1)]], number=1)
    u.ask("de010100")
    assert u.ask("fd") == "ff4001" and [m[:2] for m in sample(u)[0]] == ["01"]
    assert u.ask("e4") == "fe20"
    u.ask("de010000")
    u.now += 10
    u.c.step(u.now)
    u.c.receive(Frame(REQUEST, bytes.fromhex("de000000")), u.now)
    assert [f.data[0] for f in u.c.answers()] == [0xFF, 1]    # the message of the other list still comes


def test_start_begins_a_new_rhythm():
    u = Unit()
    set_up(u, [[("speed", 4)]], prescaler=3)
    u.ask("de010000")
    assert [len(x) for x in sample(u, 2)] == [1, 0]
    u.ask("de000000")
    u.ask("de010000")
    assert [len(x) for x in sample(u, 4)] == [1, 0, 0, 1]


def test_without_a_prescaler_every_sample_is_sent():
    u = Unit()
    for text in ("d6", "d50001", "d400000001", "d30000000001", "e20000000000", "e1ff0400" + "04200000", "de010000"):
        assert u.ask(text)[:2] == OK
    assert [len(x) for x in sample(u, 3)] == [1, 1, 1]


def test_message_with_fewer_pieces_than_before():
    u = Unit()
    set_up(u, [[("mode", 3), ("speed", 4)]])
    assert u.ask("d30000000001") == OK
    assert u.ask("de010000") == "fe2a"                        # must be filled again
    u.ask("e20000000000")
    assert u.ask("e1ff0400" + struct.pack("<I", VALUES["speed"].address).hex()) == OK
    u.ask("de010000")
    assert sample(u) == [["00" + struct.pack("<f", 10.0).hex()]]


def test_clearing_a_list_clears_every_message():
    for refill in (0, 1):
        u = Unit()
        set_up(u, [[("speed", 4)], [("gap", 4)]])
        assert u.ask("e3000000") == OK
        u.ask("e2000000%02x00" % refill)
        u.ask("e1ff0400" + struct.pack("<I", VALUES_AT).hex())
        assert u.ask("de010000") == "fe2a"


def test_all_memory_is_free_again():
    """Two lists with four messages each need everything there is. This must work again and again."""
    u = Unit()
    for _ in range(3):
        assert [u.ask(text) for text in ("d6", "d5000200", "d400000004", "d400010004")] == [OK] * 4
        assert u.ask("d400010001") == "fe29"   # this list has its messages already


def test_new_connection_forgets_the_open_question():
    """The tool asks for a seed, connects again and only then sends the right key. That is too late."""
    u = Unit()
    seed = u.seed()
    assert u.ask("ff00") == "ff05000808000101"
    assert u.ask("f704" + struct.pack("<I", key(seed)).hex()) == "fe29"
    u.unlock()
