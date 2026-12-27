"""Runs the radar network on the simulated chip and compares every measurement with the PC."""
import struct
import subprocess
from pathlib import Path

import numpy as np

from brakeguard.bench.virtual_ecu import find_renode
from brakeguard.config import PROJECT_ROOT
from brakeguard.learning.radar_net import RadarNet
from brakeguard.learning.radar_points import RadarScene

VERSIONS = {"inputs": 0, "float": 1, "8 bits": 2}
MAX_SIDE_M = 12.0             # RN_MAX_SIDE_M in radar_net.h
TICKS_PER_S = 64_000_000      # the timer of the chip
SIMULATED_MIPS = 100          # the simulator always runs 100 million instructions per simulated second


def flash_content(scene: RadarScene, measurements: int, weights: np.ndarray, small: bytes, version: str,
                  all_points: bool = True) -> bytes:
    parts = [struct.pack("<III", VERSIONS[version], measurements, all_points), np.asarray(weights, "<f4").tobytes(), small]
    for m in range(measurements):
        points = scene.points[scene.measurement(m)]
        dt = scene.time[m] - scene.time[m - 1] if m else 0.0
        parts += [struct.pack("<Ifff", len(points), dt, scene.speed[m], scene.turn[m]), points.astype("<f4").tobytes()]
    return b"".join(parts)


def checksum(scores: np.ndarray) -> int:
    """FNV-1a over all bytes, as in firmware/neural/net_main.c."""
    result = 2166136261
    for byte in scores.tobytes():
        result = (result ^ byte) * 16777619 % 2**32
    return result


def on_pc(scene: RadarScene, measurements: int, weights: np.ndarray | bytes, all_points: bool = True) -> list[int]:
    """all_points: False leaves out the points far beside the road, as rn_matters in the C code."""
    net, result = RadarNet(weights), []
    for m in range(measurements):
        net.add(scene.points[scene.measurement(m)], scene.time[m] - scene.time[m - 1] if m else 0.0, scene.speed[m],
                scene.turn[m])
        scores = net.scores()
        if isinstance(weights, bytes):  # the chip has the whole number, before the last step
            scores = net.whole_scores()
        side = np.abs(scene.points[scene.measurement(m)][:net.count, 1])
        result.append(checksum(scores if all_points else scores[side < MAX_SIDE_M]))
    return result


def on_chip(elf: Path, content: bytes, folder: Path, limit_s: float) -> tuple[list[int], np.ndarray]:
    """Checksums and number of instructions, one for each measurement."""
    if len(content) > 1024 * 1024:
        raise ValueError("The measurements do not fit into the second half of the flash")
    folder.mkdir(parents=True, exist_ok=True)
    data, text, script = folder / "flash.bin", folder / "net.txt", folder / "net.resc"
    data.write_bytes(content)
    text.unlink(missing_ok=True)
    script.write_text(f"""
mach create "ecu"
machine LoadPlatformDescription @{PROJECT_ROOT / 'firmware' / 'renode' / 'board.repl'}
sysbus.usart3 CreateFileBackend @{text} true
sysbus LoadELF @{elf}
sysbus LoadBinary @{data} 0x08100000
cpu VectorTableOffset 0x08000000
cpu PerformanceInMips {SIMULATED_MIPS}
emulation RunFor "{limit_s}"
quit
""")
    done = subprocess.run([find_renode(), "--disable-gui", "--console", "--plain", "-e", f"include @{script}"],
                          capture_output=True, text=True, timeout=1200, cwd=folder)
    lines = text.read_text().split("\n") if text.exists() else []
    if not any(line.startswith("done") for line in lines):
        raise RuntimeError(f"The chip did not finish: {lines[-3:]}\n" + done.stdout[-2000:] + done.stderr[-1000:])
    rows = [line.split() for line in lines if line.strip() and not line.startswith("done")]
    ticks = np.array([int(r[1]) for r in rows])
    return [int(r[0]) for r in rows], ticks * (SIMULATED_MIPS * 1e6 / TICKS_PER_S)
