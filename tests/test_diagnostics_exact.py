"""The fault memory byte by byte, with exact times. test_diagnostics.py uses real tester software instead."""
import pytest

from brakeguard.controller import Frame
from brakeguard.diagnostics import ANSWER, REQUEST, FaultMemory

NOW = 5000
CODES = [0xD00187, 0xD00287, 0xD00387, 0xD00083, 0xD00082, 0xD0012A, 0xD00164]


def message(*data):
    return Frame(REQUEST, bytes(data) + bytes(8 - len(data)))


def ask(memory, *request, now=NOW):
    memory.receive(message(len(request), *request), now)
    answer = memory.poll(now)
    if answer is None:
        return None
    assert answer.can_id == ANSWER and len(answer.data) == 8
    return answer.data.rstrip(b"\0").hex() if answer.data[0] >> 4 else answer.data[1:1 + answer.data[0]].hex()


def go_on(memory, now, block=0, pause=0, kind=0):
    memory.receive(message(0x30 | kind, block, pause), now)


def with_fault(bits=1, times=1, last=500):
    """Each occurrence lasts exactly `last` ms, then 10 ms without a fault."""
    memory, now = FaultMemory(), 2000
    for _ in range(times):
        for t in range(0, last + 1, 10):
            memory.update(now + t, bits, speed_cms=1000 + t, gap_cm=2000)
        now += last + 10
        memory.update(now, 0)
    return memory


@pytest.mark.parametrize("request_bytes, answer", [
    ("1001", "5001003201f4"), ("1003", "5003003201f4"),                         # session
    ("3e00", "7e00"),                                                             # tester present
    ("22f186", "62f18601"),                                                       # which session is active
    ("1901ff", "59010901" + "0000"), ("1902ff", "590209"),                       # number and list of faults
    ("1904d0018701", None), ("14ffffff", "54"),
    # Wrong length 0x13, unknown service 0x11, unknown function 0x12, unknown value 0x31.
    ("10", "7f1013"), ("100100", "7f1013"), ("1002", "7f1012"), ("1000", "7f1012"),
    ("3e", "7f3e13"), ("3e0000", "7f3e13"), ("3e01", "7f3e12"), ("3e40", "7f3e12"),
    ("22f1", "7f2213"), ("22f18900", "7f2213"), ("22f188", "7f2231"), ("22f289", "7f2231"),
    ("14ffff", "7f1413"), ("14ffffffff", "7f1413"), ("1400ffff", "7f1431"), ("14ff00ff", "7f1431"),
    ("14ffff00", "7f1431"),
    ("19", "7f1913"), ("1901", "7f1913"), ("1902ffff", "7f1913"), ("1904d00187", "7f1913"),
    ("1904d0018700ff", "7f1913"), ("1904123456ff", "7f1931"), ("1906123456ff", "7f1931"), ("1903ff", "7f1912"), ("1903", "7f1912"),
    ("1101", "7f1111"), ("27", "7f2711"),
])
def test_every_answer(request_bytes, answer):
    if answer is None:                                        # known fault that never happened: only its state
        request_bytes, answer = "1904d00187ff", "5904d0018700"
    assert ask(FaultMemory(), *bytes.fromhex(request_bytes)) == answer


@pytest.mark.parametrize("request_bytes, answer", [
    ("1081", None), ("1083", None), ("3e80", None), ("1981ff", None),           # fine, so no answer
    ("1082", "7f1012"), ("3e81", "7f3e12"), ("1983ff", "7f1912"),               # problems are always reported
    ("22f186", "62f18601"), ("14ffffff", "54"),                                  # these have no such bit
])
def test_tester_can_ask_for_silence(request_bytes, answer):
    assert ask(FaultMemory(), *bytes.fromhex(request_bytes)) == answer


@pytest.mark.parametrize("data", [
    b"", b"\x00", b"\x08" + bytes(7), b"\x02\x3e", b"\x12\x3e\x00", b"\x22\x3e\x00", b"\x30\x00\x00"])
def test_messages_that_are_no_complete_request(data):
    memory = FaultMemory()
    memory.receive(Frame(REQUEST, data), NOW)
    assert memory.poll(NOW) is None


def test_shortest_and_longest_request():
    memory = FaultMemory()
    memory.receive(Frame(REQUEST, b"\x02\x3e\x00"), NOW)      # message without unused bytes
    assert memory.poll(NOW).data[:3] == b"\x02\x7e\x00"
    memory.receive(Frame(REQUEST, b"\x01\x3e"), NOW)
    assert memory.poll(NOW).data[:4] == b"\x03\x7f\x3e\x13"
    assert ask(memory, 0x22, 0xF1, 0x86, 0, 0, 0, 0) == "7f2213"
    memory.receive(Frame(0x7E1, b"\x02\x3e\x00"), NOW)        # another control unit
    assert memory.poll(NOW) is None


def test_fault_codes():
    memory = FaultMemory()
    assert [memory.code(i) for i in range(9)] == CODES + [0, 0]


# --- Storing faults -------------------------------------------------------------------------

@pytest.mark.parametrize("last, stored", [(490, False), (500, True)])
def test_fault_must_last_half_a_second(last, stored):
    assert (ask(with_fault(last=last), 0x19, 0x01, 0x08) == "590109010001") == stored


@pytest.mark.parametrize("start, seen", [(999, False), (1000, True)])
def test_first_second_after_the_start_is_ignored(start, seen):
    memory = FaultMemory()
    memory.update(start, 1)
    assert (ask(memory, 0x19, 0x01, 0x01) == "590109010001") == seen


def test_first_snapshot_is_kept_and_occurrences_are_counted():
    memory = with_fault(times=3)
    assert ask(memory, 0x19, 0x06, 0xD0, 0x01, 0x87, 0xFF) == "10085906d0018708"  # first 6 of 8 bytes
    go_on(memory, NOW)
    assert memory.poll(NOW).data.hex() == "2101030000000000"
    ask(memory, 0x19, 0x04, 0xD0, 0x01, 0x87, 0xFF)
    go_on(memory, NOW)
    rest = b"".join(memory.poll(NOW).data[1:] for _ in range(3))
    assert rest[:4].hex() == "0103d010" and int.from_bytes(rest[4:8], "big") == 2500
    assert rest[8:12].hex() == "d01105dc" and rest[12:16].hex() == "d01207d0"       # 1500 cm/s, 2000 cm


def test_number_of_occurrences_stops_at_255():
    memory = with_fault(times=257)
    ask(memory, 0x19, 0x06, 0xD0, 0x01, 0x87, 0xFF)
    go_on(memory, NOW)
    assert memory.poll(NOW).data[1:3] == b"\x01\xff"


def test_clearing_removes_every_fault():
    memory = with_fault(bits=0b1111111)
    assert ask(memory, 0x19, 0x01, 0xFF) == "590109010007"
    assert ask(memory, 0x14, 0xFF, 0xFF, 0xFF) == "54"
    assert ask(memory, 0x19, 0x01, 0xFF) == "590109010000"


# --- Answers in several messages ------------------------------------------------------------

VERSION = b"\x62\xf1\x89brake-guard 1.0"                      # 18 bytes: 6 + 7 + 5


def start_version(now=NOW):
    memory = FaultMemory()
    memory.receive(message(3, 0x22, 0xF1, 0x89), now)
    assert memory.poll(now).data == b"\x10\x12" + VERSION[:6]
    assert memory.poll(now) is None                           # waits for permission
    return memory


def test_long_answer_byte_by_byte():
    memory = start_version()
    go_on(memory, NOW)
    assert memory.poll(NOW).data == b"\x21" + VERSION[6:13]
    assert memory.poll(NOW).data == b"\x22" + VERSION[13:] + b"\0\0"
    assert memory.poll(NOW) is None
    go_on(memory, NOW)                                        # late permission changes nothing
    assert memory.poll(NOW) is None


def test_block_of_one_message_with_a_pause():
    memory = start_version()
    go_on(memory, NOW + 900, block=1, pause=100)
    assert memory.poll(NOW + 900).data[0] == 0x21
    assert memory.poll(NOW + 1800) is None                    # the waiting time started again at 900
    go_on(memory, NOW + 1800, block=1, pause=100)
    assert memory.poll(NOW + 1800).data[0] == 0x22
    memory = start_version()
    go_on(memory, NOW, block=1, pause=100)
    memory.poll(NOW)
    go_on(memory, NOW + 1)                                    # a new permission ends the pause
    assert memory.poll(NOW + 1).data[0] == 0x22


def test_answer_of_seven_bytes_fits_into_one_message():
    memory = with_fault(bits=0b10)
    assert ask(memory, 0x19, 0x02, 0x08) == "590209d0028708"


def test_block_size_is_respected():
    memory = FaultMemory()
    for t in range(2000, 2501, 10):
        memory.update(t, 0b111111)
    memory.receive(message(3, 0x19, 0x02, 0xFF), NOW)         # 27 bytes: 6 + 7 + 7 + 7
    memory.poll(NOW)
    go_on(memory, NOW, block=2)
    assert memory.poll(NOW).data[0] == 0x21 and memory.poll(NOW).data[0] == 0x22
    assert memory.poll(NOW) is None
    assert memory.poll(NOW + 1000) is None
    go_on(memory, NOW + 1000, block=2)                        # just in time: 1000 ms are allowed
    assert memory.poll(NOW + 1000).data[0] == 0x23
    assert memory.poll(NOW + 1000) is None


@pytest.mark.parametrize("pause, ms", [(0, 0), (5, 5), (0x7F, 127), (0x80, 127), (0xF0, 127), (0xF1, 1),
                                       (0xF5, 1), (0xF9, 1), (0xFA, 127)])
def test_pause_between_messages(pause, ms):
    memory = start_version()
    go_on(memory, NOW + 3, pause=pause)
    assert memory.poll(NOW + 3).data[0] == 0x21               # the first one may come at once
    if ms:
        assert memory.poll(NOW + 3 + ms - 1) is None
    assert memory.poll(NOW + 3 + ms).data[0] == 0x22


def test_tester_says_wait_or_stop():
    memory = start_version()
    go_on(memory, NOW + 900, kind=1)                          # wait: the time starts again
    assert memory.poll(NOW + 1900) is None
    go_on(memory, NOW + 1900)
    assert memory.poll(NOW + 1900).data[0] == 0x21
    memory = start_version()
    go_on(memory, NOW, kind=2)                                # stop: too much for the tester
    go_on(memory, NOW)
    assert memory.poll(NOW) is None


@pytest.mark.parametrize("late, answered", [(1000, True), (1001, False)])
def test_permission_must_come_within_one_second(late, answered):
    memory = start_version()
    memory.poll(NOW + late)
    go_on(memory, NOW + late)
    assert (memory.poll(NOW + late) is not None) == answered


def test_too_short_permission_is_ignored():
    memory = start_version()
    memory.receive(Frame(REQUEST, b"\x30\x00"), NOW)
    assert memory.poll(NOW) is None
    memory.receive(Frame(REQUEST, b"\x30\x00\x00"), NOW)
    assert memory.poll(NOW).data[0] == 0x21


def test_new_request_replaces_an_unfinished_answer():
    memory = start_version()
    assert ask(memory, 0x3E, 0x00) == "7e00"
    go_on(memory, NOW)
    assert memory.poll(NOW) is None


def test_old_pause_does_not_delay_the_next_answer():
    memory = start_version()
    go_on(memory, NOW, pause=100)
    memory.poll(NOW)
    assert ask(memory, 0x3E, 0x00, now=NOW + 1) == "7e00"


# --- Session --------------------------------------------------------------------------------

@pytest.mark.parametrize("later, session", [(5000, "03"), (5001, "01")])
def test_extended_session_ends_after_five_quiet_seconds(later, session):
    memory = FaultMemory()
    ask(memory, 0x10, 0x03)
    memory.poll(NOW + later)
    assert ask(memory, 0x22, 0xF1, 0x86, now=NOW + later) == "62f186" + session


def test_clearing_faults_changes_nothing_else():
    memory = FaultMemory()
    ask(memory, 0x10, 0x03)
    ask(memory, 0x14, 0xFF, 0xFF, 0xFF)
    assert ask(memory, 0x22, 0xF1, 0x86) == "62f18603"
    memory.update(NOW, 0xFF)                                  # unused fault bits must not write anywhere
    assert ask(memory, 0x22, 0xF1, 0x86) == "62f18603"


def test_unused_bytes_are_zero():
    """An old, longer answer must not shine through."""
    memory = FaultMemory()
    ask(memory, 0x22, 0xF1, 0x86)
    memory.receive(message(2, 0x3E, 0x00), NOW)
    assert memory.poll(NOW).data == b"\x02\x7e" + bytes(6)


def test_tester_present_keeps_the_session():
    memory = FaultMemory()
    ask(memory, 0x10, 0x83)
    for t in range(1, 5):
        ask(memory, 0x3E, 0x80, now=NOW + 4000 * t)
    assert ask(memory, 0x22, 0xF1, 0x86, now=NOW + 17_000) == "62f18603"
    ask(memory, 0x10, 0x01, now=NOW + 17_000)
    assert ask(memory, 0x22, 0xF1, 0x86, now=NOW + 17_000) == "62f18601"
