"""Runs the control unit software on a simulated STM32H753 (Renode) with a simulated CAN bus."""
import os
import shutil
import struct
import subprocess
from pathlib import Path

from brakeguard.calibration import REQUEST as XCP_REQUEST
from brakeguard.calibration import TunableController, key, limits, values
from brakeguard.can_io.codec import CAMERA, EGO, RADAR, Sender, camera_values
from brakeguard.config import PROJECT_ROOT
from brakeguard.controller import Controller, Frame

QUANTUM = "0.0001"  # s, how finely chip and bus are kept in step


def find_renode() -> str | None:
    """Path of the renode program: from the RENODE variable, or from the search path."""
    named = os.environ.get("RENODE")
    return named if named and Path(named).exists() else shutil.which("renode")


def run_on_chip(elf: Path, frames: list[tuple[int, Frame]], folder: Path, duration_ms: int,
                extra: str = "") -> tuple[list[tuple[int, Frame]], str]:
    """frames: (time in microseconds, frame). Returns all sent messages with their time, and the text output."""
    folder.mkdir(parents=True, exist_ok=True)
    played, answers, text, script = (folder / n for n in ("in.txt", "out.txt", "uart.txt", "run.resc"))
    played.write_text("\n".join(f"{t} {f.can_id:X} {f.data.hex()}" for t, f in frames) + "\n")
    for old in (answers, text):
        old.unlink(missing_ok=True)
    script.write_text(f"""
include @{PROJECT_ROOT / 'firmware' / 'renode' / 'CanReplay.cs'}
mach create "ecu"
machine LoadPlatformDescription @{PROJECT_ROOT / 'firmware' / 'renode' / 'board.repl'}
machine LoadPlatformDescriptionFromString "replay: CAN.CanReplay @ sysbus 0x50000000"
emulation SetGlobalQuantum "{QUANTUM}"
emulation CreateCANHub "canHub"
connector Connect sysbus.fdcan1 canHub
connector Connect sysbus.replay canHub
sysbus.usart3 CreateFileBackend @{text} true
sysbus LoadELF @{elf}
cpu VectorTableOffset 0x08000000
macro reset "cpu VectorTableOffset 0x08000000"
replay Record @{answers}
replay Play @{played}
{extra}
emulation RunFor "{duration_ms / 1000}"
quit
""")
    done = subprocess.run([find_renode(), "--disable-gui", "--console", "--plain", "-e", f"include @{script}"],
                          capture_output=True, text=True, timeout=600, cwd=folder)
    if not answers.exists():
        raise RuntimeError(done.stdout[-3000:] + done.stderr[-2000:])
    sent = []
    for line in answers.read_text().splitlines():
        t, can_id, data = line.split()
        sent.append((int(t), Frame(int(can_id, 16), bytes.fromhex(data))))
    (folder / "renode.log").write_text(done.stdout + done.stderr)
    return sent, text.read_text() if text.exists() else ""


def on_pc(frames: list[tuple[int, Frame]], first_step_ms: int, steps: int, limits: dict | None = None) -> list[Frame]:
    """The same message times through the PC library: a message gets the millisecond in which it arrives."""
    controller, answers, i = Controller(limits), [], 0
    for k in range(steps):
        now = first_step_ms + 10 * k
        while i < len(frames) and frames[i][0] < now * 1000:
            controller.receive(frames[i][1], frames[i][0] // 1000)
            i += 1
        answers.append(controller.step(now)[1])
    return answers


def tuning_session() -> tuple[list[tuple[int, Frame]], list[Frame], int]:
    """An engineer measures and tunes: (messages for the chip, expected answers from the PC, number of steps).

    The seed for unlocking depends on the time. The PC version calculates it for the same millisecond, so the
    key only fits if chip and PC behave the same.
    """
    controller, senders = TunableController(), {n: Sender(n) for n in (EGO, RADAR, CAMERA)}
    limit = next(i for i in limits() if i.name == "brake_threshold").address
    place = {i.name: struct.pack("<I", i.address) for i in values()}
    ask = [(200, "ff00"), (210, "f80001"), (220, None), (230, "eb020001"), (240, "f6000000" + struct.pack("<I", limit).hex()),
           (250, "f004" + struct.pack("<f", 4.0).hex()), (260, "eb010001"),
           (270, "d6"), (271, "d50001"), (272, "d400000002"), (273, "d30000000002"), (274, "d30000000101"),
           (275, "e20000000000"), (276, "e1ff0400" + place["speed"].hex()), (277, "e1ff0100" + place["decision"].hex()),
           (278, "e20000000100"), (279, "e1ff0400" + place["needed_decel"].hex()), (280, "e0000000000001"), (281, "de010000")]
    sent, expected, requests, seed = [], [], dict(ask), 0
    for now in range(1200):
        moving = now >= 400
        frames = []
        if now > 100 and now % 20 == 5:
            frames.append(senders[EGO].frame(Speed=15.0 if moving else 0.0))
        if now > 100 and now % 80 == 25:
            gap = 26.0 + 0.02 * (now // 80 % 2)
            frames.append(senders[RADAR].frame(Gap=gap, ClosingSpeed=15.0, TargetValid=1) if moving else senders[RADAR].frame())
            frames.append(senders[CAMERA].frame(**camera_values(gap if moving else None)))
        if now in requests:
            data = bytes.fromhex(requests[now]) if requests[now] else b"\xf7\x04" + struct.pack("<I", key(seed))
            frames.append(Frame(XCP_REQUEST, data.ljust(8, b"\0")))
        for k, frame in enumerate(frames):
            sent.append((now * 1000 + 300 + 200 * k, frame))
            controller.receive(frame, now)
            answers = controller.answers()
            expected += answers
            if now == 210 and answers:
                seed = struct.unpack("<I", answers[0].data[2:6])[0]
        if (now + 1) % 10 == 0:  # the decision comes at the start of the next millisecond
            expected.append(controller.step(now + 1)[1])
            expected += controller.answers()
    return sent, expected, 1200


def by_id(frames: list[Frame], can_id: int) -> list[bytes]:
    return [f.data for f in frames if f.can_id == can_id]
