"""A driving car on a virtual CAN bus that a real measuring tool can connect to.

The car runs in its own thread: it receives sensor messages, decides, and answers the tool.
"""
import struct
import threading
import time

import can

from brakeguard.calibration import REQUEST, TunableController
from brakeguard.can_io.codec import CAMERA, EGO, RADAR, Sender, camera_values, decode
from brakeguard.controller import Frame


class CarOnBus:
    """Drives towards nothing, or towards a target. All values can be changed while it runs."""

    def __init__(self, channel: str, bus: can.BusABC | None = None):
        self.speed, self.gap = 0.0, None
        self.controller = TunableController()
        self._bus = bus or can.Bus(interface="virtual", channel=channel)
        self._senders = {n: Sender(n) for n in (EGO, RADAR, CAMERA)}
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self.now, self.status, self.sent = 0, None, []

    def __enter__(self):
        self._thread.start()
        return self

    def __exit__(self, *_):
        self._stop.set()
        self._thread.join(2)
        self._bus.shutdown()

    def _step(self) -> None:
        now, c = self.now, self.controller
        if now % 20 == 0:
            c.receive(self._senders[EGO].frame(Speed=self.speed), now)
        if now % 80 == 0:
            wobble = 0.02 * (now // 80 % 2)
            radar = dict() if self.gap is None else dict(Gap=self.gap + wobble, ClosingSpeed=self.speed, TargetValid=1)
            c.receive(self._senders[RADAR].frame(**radar), now)
            c.receive(self._senders[CAMERA].frame(**camera_values(self.gap)), now)
        self.status = decode(c.step(now)[1])
        self._answer()

    def _answer(self) -> None:
        for frame in self.controller.answers():
            self._bus.send(can.Message(arbitration_id=frame.can_id, data=frame.data, is_extended_id=False))

    def _run(self) -> None:
        begin = time.monotonic()
        while not self._stop.is_set():
            while (message := self._bus.recv(0.0005)) is not None:
                if message.arbitration_id == REQUEST:
                    self.controller.receive(Frame(REQUEST, bytes(message.data)), self.now)
                    self._answer()
            while self.now < (time.monotonic() - begin) * 1000 and not self._stop.is_set():
                self._step()
                self.now += 10


def pack(value: float, whole: bool) -> bytes:
    return struct.pack("<I", int(value)) if whole else struct.pack("<f", value)
