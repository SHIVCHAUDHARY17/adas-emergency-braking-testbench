"""Turns values into CAN frames and back, using can/brakeguard.dbc."""
from functools import lru_cache

import cantools

from brakeguard.config import PROJECT_ROOT
from brakeguard.controller import Frame

EGO, RADAR, CAMERA, STATUS = "EGO_MOTION", "RADAR_TARGET", "CAMERA_TARGET", "AEB_STATUS"
FAULT_BITS = {1: "radar missing", 2: "camera missing", 4: "vehicle signals missing",
              8: "wrong checksum", 16: "wrong counter", 32: "radar frozen", 64: "radar blind"}


@lru_cache(maxsize=1)
def database():
    return cantools.database.load_file(PROJECT_ROOT / "can" / "brakeguard.dbc")


def checksum(can_id: int, data: bytes) -> int:
    """CRC-8 SAE J1850 over the ID and the first 7 bytes. Same rule as in aeb.c."""
    crc = 0xFF
    for byte in bytes([can_id & 0xFF, can_id >> 8 & 0xFF]) + data[:7]:
        crc ^= byte
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1D) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc ^ 0xFF


class Sender:
    """Encodes one message type and adds counter and checksum, like a real control unit."""

    def __init__(self, name: str):
        self._message = database().get_message_by_name(name)
        self._limits = {s.name: (s.minimum, s.maximum) for s in self._message.signals}
        self._counter = 0

    def frame(self, **values) -> Frame:
        # A value outside the signal range is limited, as an encoder in a car would do.
        limited = {k: min(max(v, self._limits[k][0]), self._limits[k][1]) for k, v in values.items()}
        nothing = dict.fromkeys(self._limits, 0)  # signals that are not given: 0 means unknown or none
        data = bytearray(self._message.encode(nothing | limited | {"Counter": self._counter, "Checksum": 0}))
        data[7] = checksum(self._message.frame_id, bytes(data))
        self._counter = (self._counter + 1) % 16
        return Frame(self._message.frame_id, bytes(data))


def camera_values(gap: float | None) -> dict:
    """Signals of the camera message for a vehicle at this distance, or for an empty road."""
    return dict(VehicleAhead=0, Distance=0) if gap is None else dict(VehicleAhead=1, Distance=max(gap, 1.0))


def decode(frame: Frame) -> dict:
    return database().decode_message(frame.can_id, frame.data, decode_choices=False)


def fault_names(bits: int) -> list[str]:
    return [name for bit, name in FAULT_BITS.items() if bits & bit]
