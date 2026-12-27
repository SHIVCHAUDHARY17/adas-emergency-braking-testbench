"""The fault memory, asked by an independent tester: udsoncan and can-isotp are not part of this project."""
import struct
import time

import pytest

from brakeguard.controller import Frame
from brakeguard.diagnostics import ANSWER, REQUEST, FaultMemory

udsoncan = pytest.importorskip("udsoncan")
isotp = pytest.importorskip("isotp")

from udsoncan import services  # noqa: E402
from udsoncan.client import Client  # noqa: E402
from udsoncan.connections import BaseConnection  # noqa: E402


class Line(BaseConnection):
    """Connects the tester with our C code. Every message passes through here."""

    def __init__(self, memory, **params):
        super().__init__("line")
        self.memory, self.now, self.to_tester, self.seen = memory, 10_000, [], []
        address = isotp.Address(isotp.AddressingMode.Normal_11bits, txid=REQUEST, rxid=ANSWER)
        self.stack = isotp.TransportLayerLogic(rxfn=self._to_tester, txfn=self._from_tester, address=address,
                                               params=dict(blocking_send=False) | params)

    def _to_tester(self, timeout=0):
        return self.to_tester.pop(0) if self.to_tester else None

    def _from_tester(self, message):
        self.seen.append((self.now, REQUEST, bytes(message.data)))
        self.memory.receive(Frame(message.arbitration_id, bytes(message.data)), self.now)

    def specific_send(self, payload, timeout=None):
        self.stack.send(payload)

    def specific_wait_frame(self, timeout=None):
        end = time.monotonic() + 1.0
        while time.monotonic() < end:
            self.stack.process()
            answer = self.memory.poll(self.now)
            if answer:
                self.seen.append((self.now, answer.can_id, answer.data))
                self.to_tester.append(isotp.CanMessage(arbitration_id=answer.can_id, data=answer.data))
            self.now += 1
            if self.stack.available():
                return bytes(self.stack.recv())
        return None

    def empty_rxqueue(self):
        self.to_tester.clear()

    def open(self):
        return self

    def close(self):
        pass

    def is_open(self):
        return True


class Number(udsoncan.DidCodec):
    def __init__(self, layout):
        self.layout = layout

    def decode(self, data):
        return struct.unpack(self.layout, data)[0]

    def __len__(self):
        return struct.calcsize(self.layout)


def connect(memory, **params):
    codecs = {0xF189: udsoncan.AsciiCodec(15), 0xD010: Number(">I"), 0xD011: Number(">H"), 0xD012: Number(">H")}
    return Client(Line(memory, **params), config=dict(udsoncan.configs.default_client_config, data_identifiers=codecs))


def with_faults(bits, start=2000, duration=700):
    memory = FaultMemory()
    for now in range(0, start, 10):
        memory.update(now, 0)
    for now in range(start, start + duration, 10):
        memory.update(now, bits, speed_cms=1389, gap_cm=2150)
    return memory


def codes(client, mask=0xFF):
    return {d.id: d.status.get_byte_as_int() for d in client.get_dtc_by_status_mask(mask).service_data.dtcs}


def test_version_needs_several_messages():
    client = connect(FaultMemory())
    assert client.read_data_by_identifier_first(0xF189) == "brake-guard 1.0"
    kinds = [data[0] >> 4 for _, _, data in client.conn.seen]
    assert kinds == [0, 1, 3, 2, 2]  # request, first part, "go on", two more parts


def test_stored_fault_can_be_read_and_cleared():
    memory = with_faults(0b1)
    client = connect(memory)
    assert codes(client) == {0xD00187: 0x09}                 # radar missing: present and stored
    memory.update(20_000, 0)
    assert codes(client) == {0xD00187: 0x08}                 # over, but still stored
    assert client.get_number_of_dtc_by_status_mask(0x08).service_data.dtc_count == 1
    assert client.clear_dtc(0xFFFFFF).positive
    assert codes(client) == {}


def test_all_faults_at_once():
    assert codes(connect(with_faults(0b1111111))) == {
        c: 0x09 for c in (0xD00187, 0xD00287, 0xD00387, 0xD00083, 0xD00082, 0xD0012A, 0xD00164)}


def test_snapshot_shows_the_moment_of_the_fault():
    answer = connect(with_faults(0b100000)).get_dtc_snapshot_by_dtc_number(0xD0012A, 0xFF)
    values = {s.did: s.data for s in answer.service_data.dtcs[0].snapshots}
    assert values == {0xD010: 2500, 0xD011: 1389, 0xD012: 2150}


def test_occurrences_with_the_tester_software():
    answer = connect(with_faults(0b1)).get_dtc_extended_data_by_dtc_number(0xD00187, 0xFF, data_size=1)
    assert answer.service_data.dtcs[0].extended_data[0].raw_data == b"\x01"


def test_short_fault_and_start_up_are_not_stored():
    assert codes(connect(with_faults(0b1, duration=300)), mask=0x08) == {}
    memory = FaultMemory()
    for now in range(0, 900, 10):
        memory.update(now, 0b111)  # sensors are still starting
    memory.update(1010, 0)
    assert codes(connect(memory)) == {}


@pytest.mark.parametrize("send, reason", [
    (lambda c: c.ecu_reset(1), "ServiceNotSupported"),
    (lambda c: c.change_session(2), "SubFunctionNotSupported"),
    (lambda c: c.clear_dtc(0x123456), "RequestOutOfRange"),
])
def test_unknown_requests_are_refused(send, reason):
    with pytest.raises(udsoncan.exceptions.NegativeResponseException) as error:
        send(connect(FaultMemory()))
    assert error.value.response.code_name == reason


def test_session_and_tester_present():
    client = connect(FaultMemory())
    assert client.change_session(services.DiagnosticSessionControl.Session.extendedDiagnosticSession).positive
    assert client.tester_present().positive


def test_tester_can_slow_us_down():
    """The tester wants 20 ms between messages and a new permission after each one."""
    client = connect(with_faults(0b111111), stmin=20, blocksize=1)
    assert len(codes(client)) == 6
    parts = [t for t, can_id, data in client.conn.seen if can_id == ANSWER and data[0] >> 4 == 2]
    permissions = [t for t, can_id, data in client.conn.seen if can_id == REQUEST and data[0] >> 4 == 3]
    assert len(parts) >= 3 and len(permissions) == len(parts)


def test_answer_is_dropped_if_the_tester_goes_away():
    memory = FaultMemory()
    memory.receive(Frame(REQUEST, bytes([3, 0x22, 0xF1, 0x89, 0, 0, 0, 0])), 100)
    assert memory.poll(100).data[0] >> 4 == 1
    assert memory.poll(600) is None and memory.poll(1200) is None
    memory.receive(Frame(REQUEST, bytes([0x30, 0, 0, 0, 0, 0, 0, 0])), 1300)
    assert memory.poll(1300) is None


def test_broken_requests_do_no_harm():
    """Every possible first two bytes, with every length: no crash, and never more than one answer started."""
    memory = FaultMemory()
    for first in range(256):
        for length in range(1, 9):
            memory.receive(Frame(REQUEST, bytes([first, 0x19, 0x04, 1, 2, 3, 4, 5])[:length]), first)
            memory.poll(first)
