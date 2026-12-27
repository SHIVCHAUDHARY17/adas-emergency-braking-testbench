"""Virtual hardware-in-the-loop: the simulated chip brakes the simulated car. Writes docs/chip_in_the_loop.json.

Three parts: all scenarios, all faults, and real traffic with a driver who stops reacting (needs the files
of extract_scenes.py --version v1.0-trainval and run_what_if.py). Needs Renode, see run_virtual_ecu.py. About 5 minutes.
"""
import json
import os
import pickle
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

from brakeguard.bench import faults
from brakeguard.bench.chip_in_the_loop import ChipController
from brakeguard.bench.requirements import FAULT_START_MS, FOLLOWING
from brakeguard.bench.simulate import load_scenarios, run
from brakeguard.bench.what_if import Road, simulate
from brakeguard.can_io.codec import decode, fault_names
from brakeguard.config import PROJECT_ROOT
from brakeguard.data.label_tables import read_scenes
from brakeguard.data.traffic import Traffic
from scripts.build_firmware import build

REAL_CASES = 30
FOLDER = PROJECT_ROOT / "build" / "loop"


def scenario(number: int, setup: dict, elf: Path) -> dict:
    s = setup["scenarios"][number]
    pc = run(s, setup)
    with ChipController(elf, FOLDER / f"s{number}") as chip:
        here = run(s, setup, controller=chip)
        different = chip.different_from_pc()
    without = run(s, setup, enabled=False).impact_kmh
    passed = {"must_avoid": here.avoided and without > 0, "hard": here.impact_kmh < without,
              "must_ignore": here.first_brake_s is None}[s["kind"]]
    return dict(name=s["name"], kind=s["kind"], passed=passed, steps=len(chip.status), different=different,
                impact_kmh=here.impact_kmh, impact_pc_kmh=pc.impact_kmh, impact_without_kmh=without,
                closest_m=here.closest_m, closest_pc_m=pc.closest_m, brake_s=here.first_brake_s, brake_pc_s=pc.first_brake_s)


def fault(number: int, setup: dict, elf: Path) -> dict:
    name, make, text, mode = faults.LASTING_FAULTS[number]
    with ChipController(elf, FOLDER / f"f{number}") as chip:
        here = run(FOLLOWING, setup, fault=make(FAULT_START_MS), duration_s=5.0, controller=chip)
        different = chip.different_from_pc()
    found = next((t - FAULT_START_MS for t, f in here.status
                  if t >= FAULT_START_MS and text in fault_names(decode(f)["Faults"]) and decode(f)["Mode"] == mode), None)
    return dict(name=name, found_ms=found, steps=len(chip.status), different=different,
                passed=found is not None and here.first_brake_s is None)


def real_case(number: int, case: tuple, scenes: dict, setup: dict, elf: Path) -> dict:
    without, pc = case
    scene = scenes[without.scene]
    with ChipController(elf, FOLDER / f"r{number}") as chip:
        here = simulate(scene.name, Road(scene.ego), Traffic(scene), without.start_s, setup, controller=chip)
        different = chip.different_from_pc()
    return dict(scene=scene.name, start_s=without.start_s, kind=without.kind, speed_kmh=without.speed_kmh,
                steps=len(chip.status), different=different, avoided=here.crash_s is None, avoided_pc=pc.crash_s is None,
                impact_kmh=here.impact_kmh, impact_without_kmh=without.impact_kmh)


def chosen_cases(pairs: dict) -> list[tuple]:
    """One crash for each real situation, then evenly spread over the list. Chosen without looking at our result."""
    first = {}
    for name in sorted(pairs):
        for a, b in pairs[name]:
            if a.crash_s is not None and a.front:
                first.setdefault((a.scene, a.vehicle), (a, b))
    cases = list(first.values())
    return [cases[i * len(cases) // REAL_CASES] for i in range(REAL_CASES)]


def main() -> None:
    elf, setup, outputs = build(), load_scenarios(), PROJECT_ROOT / "outputs"
    cases = chosen_cases(pickle.loads((outputs / "what_if_crossing.pkl").read_bytes())["done"])
    wanted = {a.scene for a, _ in cases}
    scenes = {s.name: s for s in read_scenes(outputs / "scenes_v1.0-trainval.npz") if s.name in wanted}
    with ThreadPoolExecutor(os.cpu_count()) as pool:
        result = dict(
            chip="STM32H753, simulated with Renode",
            scenarios=list(pool.map(lambda n: scenario(n, setup, elf), range(len(setup["scenarios"])))),
            faults=list(pool.map(lambda n: fault(n, setup, elf), range(len(faults.LASTING_FAULTS)))),
            real=list(pool.map(lambda n: real_case(n, cases[n], scenes, setup, elf), range(len(cases)))))
    rows = result["scenarios"] + result["faults"] + result["real"]
    result |= dict(steps=sum(r["steps"] for r in rows), different=sum(r["different"] for r in rows))
    (PROJECT_ROOT / "docs" / "chip_in_the_loop.json").write_text(json.dumps(result, indent=1), encoding="utf-8")
    for r in result["scenarios"]:
        print(f"{'PASS' if r['passed'] else 'FAIL'}  {r['name']:<42} impact {r['impact_kmh']:.1f} km/h (PC {r['impact_pc_kmh']:.1f}, "
              f"without {r['impact_without_kmh']:.1f}), closest {r['closest_m']:.2f} m (PC {r['closest_pc_m']:.2f}), {r['different']} different")
    for r in result["faults"]:
        print(f"{'PASS' if r['passed'] else 'FAIL'}  {r['name']:<42} found after {r['found_ms']} ms, {r['different']} different")
    real = result["real"]
    print(f"Real traffic: {sum(r['avoided'] for r in real)} of {len(real)} crashes avoided, PC {sum(r['avoided_pc'] for r in real)}, "
          f"other result than the PC in {sum(r['avoided'] != r['avoided_pc'] for r in real)}")
    print(f"{result['steps']} decisions of the chip, {result['different']} different from the PC with the same messages")


if __name__ == "__main__":
    main()
