"""Packs the C controller into build/brakeguard.fmu for Simulink and other tools (Windows and Linux, 64 bit)."""
import hashlib
import subprocess
import sys
import tempfile
import zipfile
from pathlib import Path
from xml.sax.saxutils import quoteattr

from brakeguard.config import PROJECT_ROOT
from brakeguard.controller import load_limits

TARGETS = {"win64": ("x86_64-windows-gnu", "dll"), "linux64": ("x86_64-linux-gnu.2.17", "so")}
UNITS = {"m": 'm="1"', "m/s": 'm="1" s="-1"', "m/s2": 'm="1" s="-2"', "s": 's="1"'}

# Name, unit, start value, meaning. The order gives the numbers in fmu/brakeguard_fmu.c.
REAL_IN = [("speed", "m/s", 0.0, "Own speed"),
           ("acceleration", "m/s2", 0.0, "Own acceleration, negative when braking"),
           ("road_grip", "m/s2", 0.0, "Hardest braking the road allows, 0 = unknown"),
           ("gap", "m", 0.0, "Distance to the object ahead, from the radar"),
           ("closing_speed", "m/s", 0.0, "Positive when the distance gets smaller"),
           ("camera_distance", "m", 0.0, "Rough distance from the camera, 0 = none. Used to find a blind radar")]
REAL_OUT = [("brake_request", "m/s2", 0.0, "Requested deceleration"),
            ("time_to_collision", "s", 655.35, "655.35 means no target or not closing")]
INTEGER_OUT = [("decision", 0, "0 none, 1 warn, 2 brake"),
               ("mode", 0, "0 off, 1 warn only, 2 full"),
               ("faults", 0, "Sum of 1 radar missing, 2 camera missing, 4 vehicle signals missing, 8 wrong checksum, "
                             "16 wrong counter, 32 radar frozen, 64 radar blind")]
BOOLEAN_IN = [("target_valid", False, "The radar has an object ahead"),
              ("camera_sees_object", False, "The camera confirms it"),
              ("vehicle_signals_alive", True, "Set to false to stop these messages"),
              ("radar_alive", True, "Set to false to stop the radar messages"),
              ("camera_alive", True, "Set to false to stop the camera messages")]
LIMIT_UNITS = {"brake_threshold": "m/s2", "max_brake": "m/s2", "brake_delay_s": "s", "warn_lead_s": "s",
               "standstill_gap_m": "m", "min_ego_speed": "m/s", "min_closing": "m/s", "blind_max_gap_m": "m"}


def describe() -> tuple[str, str]:
    """The XML file without its GUID, and the start values for the C code."""
    limits = load_limits()
    counts = [name for name in limits if name not in LIMIT_UNITS]
    rows = []

    def add(kind, number, name, text, causality, start, unit=None):
        variability = "fixed" if causality == "parameter" else "discrete"
        initial = "" if causality == "input" else ' initial="exact"'
        value = str(start).lower() if kind == "Boolean" else start
        unit = f' unit="{unit}"' if unit else ""
        rows.append((causality, f'<ScalarVariable name="{name}" valueReference="{number}" description={quoteattr(text)} '
                                f'causality="{causality}" variability="{variability}"{initial}>'
                                f'<{kind}{unit} start="{value}"/></ScalarVariable>'))

    for i, (name, unit, start, text) in enumerate(REAL_IN + REAL_OUT):
        add("Real", i, name, text, "input" if i < len(REAL_IN) else "output", start, unit)
    first_limit = len(REAL_IN + REAL_OUT)
    for i, (name, unit) in enumerate(LIMIT_UNITS.items()):
        add("Real", first_limit + i, name, "Limit, see configs/controller.yaml", "parameter", limits[name], unit)
    for i, (name, start, text) in enumerate(INTEGER_OUT):
        add("Integer", i, name, text, "output", start)
    for i, name in enumerate(counts):
        add("Integer", len(INTEGER_OUT) + i, name, "Limit, see configs/controller.yaml", "parameter", limits[name])
    for i, (name, start, text) in enumerate(BOOLEAN_IN):
        add("Boolean", i, name, text, "input", start)

    outputs = "".join(f'<Unknown index="{i}"/>' for i, (causality, _) in enumerate(rows, 1) if causality == "output")
    units = "".join(f'<Unit name="{name}"><BaseUnit {base}/></Unit>' for name, base in UNITS.items())
    xml = f'''<?xml version="1.0" encoding="UTF-8"?>
<fmiModelDescription fmiVersion="2.0" modelName="brakeguard" guid="GUID" numberOfEventIndicators="0"
 description="Emergency braking with radar and camera. Not for use in a real vehicle." variableNamingConvention="flat">
<CoSimulation modelIdentifier="brakeguard" canHandleVariableCommunicationStepSize="true"/>
<UnitDefinitions>{units}</UnitDefinitions>
<DefaultExperiment startTime="0" stopTime="10" stepSize="0.01"/>
<ModelVariables>
{chr(10).join(row for _, row in rows)}
</ModelVariables>
<ModelStructure><Outputs>{outputs}</Outputs></ModelStructure>
</fmiModelDescription>
'''
    defaults = [f"u->real[FIRST_LIMIT + {i}] = {limits[n]!r};" for i, n in enumerate(LIMIT_UNITS)]
    defaults += [f"u->integer[FIRST_COUNT + {i}] = {limits[n]};" for i, n in enumerate(counts)]
    return xml, "\n".join(defaults) + "\n"


def build(target: Path, platforms=tuple(TARGETS)) -> Path:
    """Needs the pip package ziglang, which can compile for Windows and Linux on any computer."""
    xml, defaults = describe()
    sources = [PROJECT_ROOT / "fmu" / "brakeguard_fmu.c", PROJECT_ROOT / "controller" / "src" / "aeb.c"]
    include = PROJECT_ROOT / "controller" / "include"
    content = [f.read_bytes().replace(b"\r\n", b"\n") for f in [*sources, include / "aeb.h"]]
    digest = hashlib.md5(b"".join(content) + xml.encode() + defaults.encode()).hexdigest()
    guid = "{" + "-".join((digest[:8], digest[8:12], digest[12:16], digest[16:20], digest[20:])) + "}"
    target.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory() as folder, zipfile.ZipFile(target, "w", zipfile.ZIP_DEFLATED) as package:
        (Path(folder) / "defaults.h").write_text(defaults, encoding="utf-8")
        package.writestr("modelDescription.xml", xml.replace("GUID", guid, 1))
        for platform in platforms:
            machine, suffix = TARGETS[platform]
            library = Path(folder) / f"brakeguard.{suffix}"
            subprocess.run([sys.executable, "-m", "ziglang", "cc", "-target", machine, "-std=c99", "-O2", "-ffp-contract=off", "-s", "-Wall",
                            "-Wextra", "-shared", *(["-fPIC"] if suffix == "so" else []), f'-DGUID="{guid}"',
                            f"-I{include}", f"-I{folder}", *map(str, sources), "-lm", "-o", str(library)], check=True)
            package.write(library, f"binaries/{platform}/{library.name}")
    return target


def main() -> None:
    target = build(PROJECT_ROOT / "build" / "brakeguard.fmu")
    print(f"{target.relative_to(PROJECT_ROOT)}, {target.stat().st_size // 1024} KB")


if __name__ == "__main__":
    main()
