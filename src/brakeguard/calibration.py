"""Measuring and tuning over CAN (controller/src/xcp.c) on the PC, and the list of all names for the tool."""
import ctypes
from dataclasses import dataclass

from brakeguard.controller import Controller, Decision, Frame, _Config, _Frame, _load, load_limits

REQUEST, ANSWER = 0x7F0, 0x7F1
LIMITS_AT, VALUES_AT = 0x1000, 0x2000

LIMIT_TEXT = {
    "brake_threshold": ("m/s2", "Brake when at least this deceleration is needed"),
    "max_brake": ("m/s2", "Deceleration that we request"),
    "brake_delay_s": ("s", "Time until the brakes really work"),
    "warn_lead_s": ("s", "How much earlier than braking we want to warn"),
    "standstill_gap_m": ("m", "Distance to keep when stopped"),
    "min_ego_speed": ("m/s", "Do not start below this speed"),
    "min_closing": ("m/s", "Ignore slower approaches"),
    "blind_max_gap_m": ("m", "The radar must see what the camera sees up to here"),
    "confirm_frames": ("", "Radar messages in a row that must agree"),
    "frozen_frames": ("", "Identical radar messages in a row that mean frozen"),
    "radar_timeout_ms": ("ms", "Longest pause between radar messages"),
    "camera_timeout_ms": ("ms", "Longest pause between camera messages"),
    "ego_timeout_ms": ("ms", "Longest pause between vehicle messages"),
    "warn_hold_ms": ("ms", "How long a warning stays"),
    "fault_hold_ms": ("ms", "How long a checksum or counter fault stays visible"),
    "blind_ms": ("ms", "Camera and radar may disagree this long"),
}
# Same order as the list of measured values in xcp.h: name, whole number?, unit, largest value, text
VALUES = [
    ("time_ms", True, "ms", 4294967295, "Time since the start"),
    ("speed", False, "m/s", 655.35, "Own speed"),
    ("acceleration", False, "m/s2", 327.68, "Own acceleration"),
    ("road_grip", False, "m/s2", 25.5, "Braking that the road allows, 0 means unknown"),
    ("gap", False, "m", 655.35, "Distance to the target"),
    ("closing_speed", False, "m/s", 327.68, "Positive when the distance gets smaller"),
    ("decision", True, "", 2, "0 none, 1 warn, 2 brake"),
    ("mode", True, "", 2, "0 off, 1 warn only, 2 full"),
    ("faults", True, "", 255, "Fault bits as in AEB_STATUS"),
    ("brake_request", False, "m/s2", 655.35, "Requested deceleration"),
    ("needed_decel", False, "m/s2", 99, "Deceleration needed to avoid the crash"),
    ("disagree_ms", True, "ms", 3000, "How long camera and radar disagree"),
    ("skipped", True, "", 4294967295, "Samples left out because the bus was too slow"),
]


@dataclass(frozen=True)
class Item:
    name: str
    address: int
    whole: bool
    unit: str
    low: float
    high: float
    text: str

    @property
    def layout(self) -> str:
        return "<I" if self.whole else "<f"


def limits() -> list[Item]:
    """All limits with their allowed ranges. The ranges come from the C code."""
    lib, items = _load(), []
    lib.xcp_range.argtypes = [ctypes.c_uint32, ctypes.POINTER(ctypes.c_float), ctypes.POINTER(ctypes.c_float)]
    lib.xcp_range.restype = ctypes.c_bool
    for i, (name, kind) in enumerate(_Config._fields_):
        low, high = ctypes.c_float(), ctypes.c_float()
        if not lib.xcp_range(i, ctypes.byref(low), ctypes.byref(high)):
            raise ValueError(f"{name} has no range in xcp.c")
        unit, text = LIMIT_TEXT[name]
        items.append(Item(name, LIMITS_AT + 4 * i, kind is ctypes.c_uint32, unit, round(low.value, 4), round(high.value, 4), text))
    return items


def values() -> list[Item]:
    return [Item(name, VALUES_AT + 4 * i, whole, unit, -high if name in ("acceleration", "closing_speed") else 0, high, text)
            for i, (name, whole, unit, high, text) in enumerate(VALUES)]


def key(seed: int) -> int:
    lib = _load()
    lib.xcp_key.argtypes, lib.xcp_key.restype = [ctypes.c_uint32], ctypes.c_uint32
    return lib.xcp_key(seed)


class TunableController(Controller):
    """The controller together with the XCP part, as in the control unit."""

    def __init__(self, changed: dict | None = None):
        settings = changed or load_limits()
        super().__init__(settings)
        lib = self._lib
        lib.xcp_size.restype = ctypes.c_uint32
        lib.xcp_init.argtypes = [ctypes.c_void_p, ctypes.POINTER(_Config)]
        lib.xcp_on_frame.argtypes = [ctypes.c_void_p, ctypes.POINTER(_Frame), ctypes.c_void_p, ctypes.c_uint32]
        lib.xcp_sample.argtypes = [ctypes.c_void_p, ctypes.c_void_p, ctypes.POINTER(_Frame), ctypes.c_uint32]
        lib.xcp_poll.argtypes = [ctypes.c_void_p, ctypes.POINTER(_Frame)]
        lib.xcp_poll.restype = ctypes.c_bool
        self._xcp = (ctypes.c_uint64 * (lib.xcp_size() // 8 + 2))()
        ctypes.memset(self._xcp, 0xAA, ctypes.sizeof(self._xcp))  # memory is never clean on a real chip
        lib.xcp_init(self._xcp, ctypes.byref(_Config(**settings)))

    def receive(self, frame: Frame, now_ms: int) -> bool:
        if frame.can_id != REQUEST:
            return super().receive(frame, now_ms)
        raw = _Frame(frame.can_id, len(frame.data), (ctypes.c_uint8 * 8)(*frame.data))
        self._lib.xcp_on_frame(self._xcp, ctypes.byref(raw), self._pointer, now_ms)
        return True

    def step(self, now_ms: int) -> tuple[Decision, Frame]:
        result = super().step(now_ms)
        self._lib.xcp_sample(self._xcp, self._pointer, ctypes.byref(self._out), now_ms)
        return result

    def answers(self) -> list[Frame]:
        """All XCP messages that are waiting to be sent."""
        found, out = [], _Frame()
        while self._lib.xcp_poll(self._xcp, ctypes.byref(out)):
            if out.dlc > 8:
                raise ValueError(f"A CAN message has at most 8 bytes, not {out.dlc}")
            found.append(Frame(out.id, bytes(out.data[:out.dlc])))
        return found
