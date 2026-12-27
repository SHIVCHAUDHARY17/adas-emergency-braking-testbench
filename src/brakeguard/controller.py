"""Builds the C controller and calls it with CAN frames."""
import ctypes
import hashlib
import importlib.util
import os
import shutil
import subprocess
import sys
from dataclasses import dataclass
from enum import IntEnum
from pathlib import Path

import yaml

from brakeguard.config import PROJECT_ROOT

SOURCES = sorted((PROJECT_ROOT / "controller" / "src").glob("*.c"))
HEADERS = sorted((PROJECT_ROOT / "controller" / "include").glob("*.h"))


# Some processors multiply and add in one step, with other rounding. Then the last digit differs between computers.
SAME_ROUNDING = "-ffp-contract=off"


class Decision(IntEnum):
    NONE = 0
    WARN = 1
    BRAKE = 2


class _Frame(ctypes.Structure):
    _fields_ = [("id", ctypes.c_uint32), ("dlc", ctypes.c_uint8), ("data", ctypes.c_uint8 * 8)]


class _Config(ctypes.Structure):
    # Same order and types as aeb_config_t in aeb.h.
    _fields_ = [(name, ctypes.c_float) for name in (
        "brake_threshold", "max_brake", "brake_delay_s", "warn_lead_s", "standstill_gap_m",
        "min_ego_speed", "min_closing", "blind_max_gap_m")] + [(name, ctypes.c_uint32) for name in (
            "confirm_frames", "frozen_frames", "radar_timeout_ms", "camera_timeout_ms", "ego_timeout_ms",
            "warn_hold_ms", "fault_hold_ms", "blind_ms")]


@dataclass(frozen=True)
class Frame:
    """One CAN message: ID and 8 data bytes."""
    can_id: int
    data: bytes


def compiler() -> list[str]:
    for name in (os.environ.get("CC"), "gcc", "clang", "cc"):
        if name and shutil.which(name):
            return [name]
    if importlib.util.find_spec("ziglang"):  # C compiler from pip, used on Windows
        return [sys.executable, "-m", "ziglang", "cc"]
    raise RuntimeError("No C compiler found. Run: python -m pip install ziglang")


def build_library() -> Path:
    """Compile once. The file name holds a hash of the source, so a change triggers a new build."""
    if os.environ.get("BRAKEGUARD_LIBRARY"):  # a library with a bug on purpose, see bench/mutation.py
        return Path(os.environ["BRAKEGUARD_LIBRARY"])
    digest = hashlib.sha256(SAME_ROUNDING.encode() + b"".join(p.read_bytes() for p in SOURCES + HEADERS)).hexdigest()[:12]
    suffix = {"win32": ".dll", "darwin": ".dylib"}.get(sys.platform, ".so")
    library = PROJECT_ROOT / "build" / f"aeb_{digest}{suffix}"
    if not library.exists():
        library.parent.mkdir(exist_ok=True)
        command = compiler() + ["-std=c99", "-O2", SAME_ROUNDING, "-Wall", "-Wextra", "-shared"]
        if sys.platform != "win32":
            command.append("-fPIC")
        command += [f"-I{HEADERS[0].parent}", *map(str, SOURCES), "-o", str(library)]
        subprocess.run(command, check=True)
    return library


_library = None


def _load() -> ctypes.CDLL:
    global _library
    if _library is None:
        lib = ctypes.CDLL(str(build_library()))
        lib.aeb_size.restype = ctypes.c_uint32
        lib.aeb_init.argtypes = [ctypes.c_void_p, ctypes.POINTER(_Config)]
        lib.aeb_init.restype = None
        lib.aeb_on_frame.argtypes = [ctypes.c_void_p, ctypes.POINTER(_Frame), ctypes.c_uint32]
        lib.aeb_on_frame.restype = ctypes.c_bool
        lib.aeb_step.argtypes = [ctypes.c_void_p, ctypes.c_uint32, ctypes.POINTER(_Frame)]
        lib.aeb_step.restype = ctypes.c_int
        lib.aeb_checksum.argtypes = [ctypes.c_uint32, ctypes.POINTER(ctypes.c_uint8)]
        lib.aeb_checksum.restype = ctypes.c_uint8
        lib.aeb_needed_decel.argtypes = [ctypes.c_float] * 4
        lib.aeb_needed_decel.restype = ctypes.c_float
        _library = lib
    return _library


def load_limits(**changes) -> dict:
    """Limits from configs/controller.yaml, with optional changes for experiments."""
    limits = yaml.safe_load((PROJECT_ROOT / "configs" / "controller.yaml").read_text(encoding="utf-8"))
    expected = {name for name, _ in _Config._fields_}
    if set(limits) != expected:
        raise ValueError(f"controller.yaml does not match aeb_config_t: {set(limits) ^ expected}")
    unknown = set(changes) - expected
    if unknown:
        raise ValueError(f"Unknown limits: {unknown}")
    return limits | changes


def needed_decel(gap: float, closing: float, delay_s: float, standstill_gap: float) -> float:
    return _load().aeb_needed_decel(gap, closing, delay_s, standstill_gap)


def checksum_in_c(can_id: int, data: bytes) -> int:
    return _load().aeb_checksum(can_id, (ctypes.c_uint8 * 8)(*data))


class Controller:
    """The C controller. It only sees frame bytes and the time, like on a real bus."""

    def __init__(self, limits: dict | None = None):
        self._lib = _load()
        self._state = ctypes.create_string_buffer(self._lib.aeb_size() + 16)
        address = ctypes.addressof(self._state)
        self._pointer = ctypes.c_void_p((address + 15) & ~15)
        self._out = _Frame()
        for memory in (self._state, self._out):  # memory is never clean on a real chip
            ctypes.memset(ctypes.byref(memory), 0xAA, ctypes.sizeof(memory))
        self._lib.aeb_init(self._pointer, ctypes.byref(_Config(**(limits or load_limits()))))

    def receive(self, frame: Frame, now_ms: int) -> bool:
        """Returns False if the controller rejected the message."""
        raw = _Frame(frame.can_id, len(frame.data), (ctypes.c_uint8 * 8)(*frame.data))
        return self._lib.aeb_on_frame(self._pointer, ctypes.byref(raw), now_ms)

    def step(self, now_ms: int) -> tuple[Decision, Frame]:
        decision = self._lib.aeb_step(self._pointer, now_ms, ctypes.byref(self._out))
        return Decision(decision), Frame(self._out.id, bytes(self._out.data[:self._out.dlc]))
