"""The simulated car and the simulated chip react to each other: a virtual hardware-in-the-loop test.

Until now, the chip got recorded messages. Here its answer changes what happens next: it asks for
braking, the car slows down, the radar measures a different distance, and the chip sees that.
Both take turns in steps of 10 ms. One step in detail, in the time of the chip:

    104.1 ms  the car sends its messages, they arrive at 104.3, 104.5 and 104.7 ms
    110.0 ms  the chip decides and sends its status
    114.1 ms  the car reacts to the status, and sends the next messages

The clock of the chip and the clock of the test bench are never exactly the same (here 0.02 ms per second).
So messages arrive in the middle of a millisecond. At the edge, both sides would write down different times.
"""
import socket
import subprocess
from pathlib import Path

from brakeguard.bench.virtual_ecu import QUANTUM, find_renode, on_pc
from brakeguard.can_io.codec import decode
from brakeguard.config import PROJECT_ROOT
from brakeguard.controller import Decision, Frame

FIRST_STEP_US, PERIOD_US = 104_100, 10_000
BETWEEN_FRAMES_US = 200
MOST_FRAMES = 3           # in one step, otherwise they would reach the next millisecond
STATUS_ID = 0x300


class ChipController:
    """Can be used like controller.Controller, but the decision comes from the simulated chip."""

    def __init__(self, elf: Path, folder: Path):
        folder.mkdir(parents=True, exist_ok=True)
        self.received: list[tuple[int, Frame]] = []   # time of the chip in microseconds, message
        self.status: list[tuple[int, Frame]] = []
        self._waiting: list[Frame] = []
        self._steps = 0
        self._text = folder / "loop_uart.txt"
        self._text.unlink(missing_ok=True)
        server = socket.create_server(("127.0.0.1", 0))
        script = folder / "loop.resc"
        script.write_text(f"""
include @{PROJECT_ROOT / 'firmware' / 'renode' / 'CanBridge.cs'}
mach create "ecu"
machine LoadPlatformDescription @{PROJECT_ROOT / 'firmware' / 'renode' / 'board.repl'}
machine LoadPlatformDescriptionFromString "bridge: CAN.CanBridge @ sysbus 0x50000000"
emulation SetGlobalQuantum "{QUANTUM}"
emulation CreateCANHub "canHub"
connector Connect sysbus.fdcan1 canHub
connector Connect sysbus.bridge canHub
sysbus.usart3 CreateFileBackend @{self._text} true
sysbus LoadELF @{elf}
cpu VectorTableOffset 0x08000000
macro reset "cpu VectorTableOffset 0x08000000"
bridge Connect {server.getsockname()[1]} {FIRST_STEP_US} {PERIOD_US}
start
""")
        self._log = open(folder / "loop.log", "w")
        self._renode = subprocess.Popen([find_renode(), "--disable-gui", "--console", "--plain", "-e", f"include @{script}"],
                                        stdin=subprocess.PIPE, stdout=self._log, stderr=self._log, cwd=folder)
        server.settimeout(60)
        try:
            self._line = server.accept()[0].makefile("rw", newline="\n")
            self._read()  # the chip has started, it waits for the first messages
        except OSError as error:
            self.close()
            raise RuntimeError(f"The simulator did not answer, see {folder / 'loop.log'}") from error
        finally:
            server.close()

    def _read(self) -> list[tuple[int, Frame]]:
        sent = []
        for line in self._line:
            if line == "step\n":
                return sent
            time, can_id, data = line.split()
            sent.append((int(time), Frame(int(can_id, 16), bytes.fromhex(data))))
        raise RuntimeError("The simulator has stopped")

    def receive(self, frame: Frame, now_ms: int) -> None:
        self._waiting.append(frame)

    def step(self, now_ms: int) -> tuple[Decision, Frame]:
        """Both sides move on by 10 ms. now_ms must go up in steps of 10, as in the simulation."""
        if now_ms != 10 * self._steps:
            raise ValueError(f"Step {self._steps} is at {10 * self._steps} ms, not at {now_ms} ms")
        if len(self._waiting) > MOST_FRAMES:
            raise ValueError(f"{len(self._waiting)} messages in one step, at most {MOST_FRAMES} fit")
        begin = FIRST_STEP_US + PERIOD_US * self._steps
        for n, frame in enumerate(self._waiting):
            delay = BETWEEN_FRAMES_US * (n + 1)
            self.received.append((begin + delay, frame))
            self._line.write(f"{delay} {frame.can_id:X} {frame.data.hex()}\n")
        self._line.write("step\n")
        self._line.flush()
        self._waiting = []
        self._steps += 1
        answers = [(t, f) for t, f in self._read() if f.can_id == STATUS_ID]
        if len(answers) != 1:
            raise RuntimeError(f"{len(answers)} status messages in step {self._steps}, expected 1")
        self.status += answers
        return Decision(int(decode(answers[0][1])["Decision"])), answers[0][1]

    def different_from_pc(self) -> int:
        """Gives the PC version the same messages at the same time. How many of its answers are different?"""
        before = FIRST_STEP_US // PERIOD_US  # steps of the chip before the car starts
        expected = on_pc(self.received, 10, before + len(self.status))[before:]
        return sum(f != e for (_, f), e in zip(self.status, expected))

    @property
    def text(self) -> str:
        return self._text.read_text() if self._text.exists() else ""

    def close(self) -> None:
        self._renode.kill()
        self._renode.wait()
        self._log.close()

    def __enter__(self) -> "ChipController":
        return self

    def __exit__(self, *_) -> None:
        self.close()
