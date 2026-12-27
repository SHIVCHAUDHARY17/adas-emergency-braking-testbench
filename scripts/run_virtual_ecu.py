"""Runs the control unit software on a simulated STM32H753 and compares it with the PC, message by message.

Needs Renode 1.17 (https://github.com/renode/renode). Set RENODE to the path of the program.
Writes docs/virtual_ecu.json. About 5 minutes.
"""
import argparse
import json
from pathlib import Path

from brakeguard.bench import faults
from brakeguard.bench.requirements import FOLLOWING
from brakeguard.bench.simulate import load_scenarios, run
from brakeguard.bench.virtual_ecu import by_id, on_pc, run_on_chip, tuning_session
from brakeguard.calibration import ANSWER as XCP_ANSWER
from brakeguard.can_io.codec import decode, fault_names
from brakeguard.can_io.log import read_log
from brakeguard.config import PROJECT_ROOT
from brakeguard.controller import Frame
from brakeguard.diagnostics import ANSWER, REQUEST
from scripts.build_firmware import build

START_US = 104_500  # messages arrive in the middle of a millisecond
STATUS_ID = 0x300


def compare(name: str, received: list, elf: Path, folder: Path) -> dict:
    frames = [(START_US + 1000 * t, f) for t, f in received]
    sent, _ = run_on_chip(elf, frames, folder, frames[-1][0] // 1000 + 50)
    chip = [(t, f) for t, f in sent if f.can_id == STATUS_ID]
    expected = (frames[-1][0] // 1000 + 50) // 10
    if len(chip) < expected - 2:  # happened on a very busy computer
        raise RuntimeError(f"{name}: the simulator stopped early, {len(chip)} of {expected} messages")
    pc = on_pc(frames, 10, len(chip))
    late = max(t - 10_000 * (k + 1) for k, (t, _) in enumerate(chip))
    row = dict(name=name, received=len(frames), sent=len(chip),
               different=sum(a != b for (_, a), b in zip(chip, pc)), latest_us=late,
               decisions=sorted({decode(f)["Decision"] for _, f in chip}),
               faults=sorted({n for _, f in chip[60:] for n in fault_names(decode(f)["Faults"])}))
    print(f"{name:<45} {row['received']:>5} in, {row['sent']:>5} out, {row['different']} different, "
          f"sent at most {late / 1000:.1f} ms after the 10 ms mark", flush=True)
    return row


def diagnostics(elf: Path, folder: Path) -> dict:
    """Radar goes silent. Then a tester asks for the stored faults, clears them and asks again."""
    drive = run(FOLLOWING, load_scenarios(), fault=faults.silent("RADAR_TARGET", 2000), duration_s=5.0)
    frames = [(START_US + 1000 * t, f) for t, f in drive.received]
    ask = lambda ms, *data: (ms * 1000 + 300, Frame(REQUEST, bytes(data).ljust(8, b"\0")))
    frames += [ask(4000, 3, 0x19, 0x02, 0xFF), ask(4100, 4, 0x14, 0xFF, 0xFF, 0xFF), ask(4120, 3, 0x19, 0x02, 0x08),
               ask(4200, 3, 0x22, 0xF1, 0x89), ask(4210, 0x30)]
    sent, _ = run_on_chip(elf, sorted(frames, key=lambda f: f[0]), folder, 4400)
    answers = [f.data.hex() for _, f in sent if f.can_id == ANSWER]
    print("diagnostics:", answers)
    return dict(answers=answers)


def tuning(elf: Path, folder: Path) -> dict:
    """An engineer connects, unlocks, lowers the brake limit and records values. Then the car must brake."""
    frames, expected, duration = tuning_session()
    sent, text = run_on_chip(elf, frames, folder, duration)
    chip, pc = by_id([f for _, f in sent], XCP_ANSWER), by_id(expected, XCP_ANSWER)
    different = sum(a != b for a, b in zip(chip, pc)) + max(abs(len(chip) - len(pc)) - 2, 0)
    print(f"tuning: {len(chip)} answers and measured messages, {different} different from the PC, braked: {'BRAKE' in text}")
    return dict(messages=len(chip), different=different, braked="BRAKE" in text)


def watchdog(folder: Path) -> dict:
    """A special build gets stuck once after 1 s. The watchdog must restart it."""
    elf = build("firmware_hang", ("TEST_HANG_AT_MS=1000",))
    sent, text = run_on_chip(elf, [(START_US, Frame(0x100, bytes(8)))], folder, 1500)
    times = [t for t, f in sent if f.can_id == STATUS_ID]
    pause = max(b - a for a, b in zip(times, times[1:])) / 1000
    print(f"watchdog: longest silence {pause:.0f} ms, text: {text.splitlines()}")
    return dict(longest_silence_ms=pause, text=text.splitlines())


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--log", type=Path, action="append", default=[], help="also replay this CAN log (.blf)")
    args = parser.parse_args()
    folder, elf, setup = PROJECT_ROOT / "build" / "ecu", build(), load_scenarios()
    rows = [compare(s["name"], run(s, setup).received, elf, folder) for s in setup["scenarios"]]
    for name, make, *_ in faults.LASTING_FAULTS:
        rows.append(compare(name, run(FOLLOWING, setup, fault=make(2000), duration_s=4.0).received, elf, folder))
    rows += [compare(f"Real drive {log.stem}", read_log(log), elf, folder) for log in args.log]
    result = dict(chip="STM32H753, simulated with Renode", program_bytes=program_size(elf), runs=rows,
                  sent=sum(r["sent"] for r in rows), different=sum(r["different"] for r in rows),
                  latest_us=max(r["latest_us"] for r in rows), diagnostics=diagnostics(elf, folder),
                  tuning=tuning(elf, folder),
                  watchdog=watchdog(folder))
    (PROJECT_ROOT / "docs" / "virtual_ecu.json").write_text(json.dumps(result, indent=1), encoding="utf-8")
    print(f"{result['sent']} messages from the chip, {result['different']} different from the PC")


def program_size(elf: Path) -> int:
    """Bytes in flash: all parts of the file that are loaded from flash addresses."""
    import struct
    raw = elf.read_bytes()
    offset, count = struct.unpack_from("<I", raw, 28)[0], struct.unpack_from("<H", raw, 44)[0]
    parts = [struct.unpack_from("<8I", raw, offset + 32 * i) for i in range(count)]
    return sum(p[4] for p in parts if p[0] == 1 and 0x08000000 <= p[3] < 0x08200000)


if __name__ == "__main__":
    main()
