"""Builds the control unit software for the STM32H753: build/firmware.elf. Needs the pip package ziglang."""
import subprocess
import sys

from brakeguard.config import PROJECT_ROOT
from brakeguard.controller import _Config, load_limits

FIRMWARE, NEURAL = PROJECT_ROOT / "firmware", PROJECT_ROOT / "neural"
# -ffp-contract=off: multiply and add stay two steps, as on the PC. Otherwise the last digit can differ.
FLAGS = ["-target", "thumb-freestanding-eabihf", "-mcpu=cortex_m7+fp_armv8d16sp", "-std=c99", "-O2", "-g", "-Wall", "-Wextra",
         "-ffp-contract=off", "-ffreestanding", "-fno-builtin", "-ffunction-sections", "-nostdlib", "-fno-sanitize=all"]


def limits_header() -> str:
    limits = load_limits()
    values = [f"{float(limits[name])!r}f" if kind.__name__ == "c_float" else f"{limits[name]}u"
              for name, kind in _Config._fields_]
    return "/* Made by scripts/build_firmware.py from configs/controller.yaml. */\n#define AEB_LIMITS { " + ", ".join(
        values) + " }\n"


def build(name: str = "firmware", defines: tuple[str, ...] = ()):
    """The braking function as a program for the chip."""
    sources = sorted((FIRMWARE / "src").glob("*.c")) + sorted((PROJECT_ROOT / "controller" / "src").glob("*.c"))
    return _compile(name, sources, [*(f"-D{d}" for d in defines)])


def build_network(name: str = "radar_net", defines: tuple[str, ...] = ()):
    """Only the radar network, for the comparison with the PC. Same rounding rules as on the PC."""
    sources = [f for f in sorted((FIRMWARE / "src").glob("*.c")) if f.name != "main.c"]
    sources += [FIRMWARE / "neural" / "net_main.c", NEURAL / "radar_net.c", NEURAL / "radar_net8.c"]
    return _compile(name, sources, [f"-I{NEURAL}", *(f"-D{d}" for d in defines)])


def _compile(name: str, sources: list, options: list[str]):
    out = PROJECT_ROOT / "build"
    out.mkdir(exist_ok=True)
    (out / "limits.h").write_text(limits_header(), encoding="utf-8")
    target = out / f"{name}.elf"
    subprocess.run([sys.executable, "-m", "ziglang", "cc", *FLAGS, *options,
                    f"-I{FIRMWARE / 'include'}", f"-I{PROJECT_ROOT / 'controller' / 'include'}", f"-I{out}",
                    f"-Wl,-T,{FIRMWARE / 'link.ld'}", "-Wl,--gc-sections", *map(str, sources), "-o", str(target)],
                   check=True)
    return target


if __name__ == "__main__":
    print(build())
    print(build_network())
