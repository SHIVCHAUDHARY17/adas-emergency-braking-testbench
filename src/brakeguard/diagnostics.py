"""Calls the fault memory (controller/src/diag.c) on the PC, for tests."""
import ctypes

from brakeguard.controller import Frame, _Frame, _load

REQUEST, ANSWER = 0x7E0, 0x7E8


class _Snapshot(ctypes.Structure):
    _fields_ = [("time_ms", ctypes.c_uint32), ("speed_cms", ctypes.c_uint16), ("gap_cm", ctypes.c_uint16)]


class FaultMemory:
    def __init__(self):
        lib = _load()
        lib.diag_size.restype = lib.diag_code.restype = ctypes.c_uint32
        lib.diag_init.argtypes = [ctypes.c_void_p]
        lib.diag_update.argtypes = [ctypes.c_void_p, ctypes.c_uint8, ctypes.POINTER(_Snapshot)]
        lib.diag_on_frame.argtypes = [ctypes.c_void_p, ctypes.POINTER(_Frame), ctypes.c_uint32]
        lib.diag_poll.argtypes = [ctypes.c_void_p, ctypes.c_uint32, ctypes.POINTER(_Frame)]
        lib.diag_poll.restype = ctypes.c_bool
        self._lib = lib
        self._state = (ctypes.c_uint64 * (lib.diag_size() // 8 + 2))()
        ctypes.memset(self._state, 0xAA, ctypes.sizeof(self._state))  # memory is never clean on a real chip
        lib.diag_init(self._state)

    def update(self, now_ms: int, faults: int, speed_cms: int = 0, gap_cm: int = 0) -> None:
        self._lib.diag_update(self._state, faults, ctypes.byref(_Snapshot(now_ms, speed_cms, gap_cm)))

    def receive(self, frame: Frame, now_ms: int) -> None:
        raw = _Frame(frame.can_id, len(frame.data), (ctypes.c_uint8 * 8)(*frame.data))
        self._lib.diag_on_frame(self._state, ctypes.byref(raw), now_ms)

    def poll(self, now_ms: int) -> Frame | None:
        out = _Frame()
        ctypes.memset(ctypes.byref(out), 0xAA, ctypes.sizeof(out))
        if not self._lib.diag_poll(self._state, now_ms, ctypes.byref(out)):
            return None
        if out.dlc > 8:
            raise ValueError(f"A CAN message has at most 8 bytes, not {out.dlc}")
        return Frame(out.id, bytes(out.data[:out.dlc]))

    def code(self, index: int) -> int:
        return self._lib.diag_code(index)
