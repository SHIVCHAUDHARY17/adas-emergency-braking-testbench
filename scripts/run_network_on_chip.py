"""Runs the radar network on the simulated STM32H753 with one real scene. Writes docs/radar_net_chip.json.

Compares every measurement with the PC and counts the instructions. Needs Renode, see run_virtual_ecu.py,
and the networks from  train_radar_net.py --trial.
"""
import argparse
import json

import numpy as np

from brakeguard.bench.chip_network import MAX_SIDE_M, flash_content, on_chip, on_pc
from brakeguard.config import PROJECT_ROOT
from brakeguard.learning.radar_points import load
from scripts.build_firmware import build_network


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--scene", default="scene-0796", help="the scene with the most radar points")
    parser.add_argument("--measurements", type=int, default=0, help="only the first ones, 0 for all")
    args = parser.parse_args()
    outputs = PROJECT_ROOT / "outputs"
    scene = next(s for s in load(outputs / "radar_v1.0-mini.npz") if s.name == args.scene)
    count = args.measurements or len(scene.time)
    weights = np.load(outputs / f"radar_net_without_{scene.name}.npy")
    small = (outputs / f"radar_net_without_{scene.name}.bin").read_bytes()
    elf, plain = build_network(), build_network("radar_net_plain", ("RN8_PLAIN_C",))
    runs = {}
    for name, program, version, on_the_pc, size, all_points in (
            ("inputs only", elf, "inputs", None, 0, True), ("float", elf, "float", weights, 4 * len(weights), True),
            ("8 bits, plain C", plain, "8 bits", small, len(small), True),
            ("8 bits, special instructions", elf, "8 bits", small, len(small), True),
            ("8 bits, only points that matter", elf, "8 bits", small, len(small), False)):
        sums, instructions = on_chip(program, flash_content(scene, count, weights, small, version, all_points),
                                     PROJECT_ROOT / "build" / "net", limit_s=0.12 * count)
        different = None if on_the_pc is None else sum(a != b for a, b in zip(sums, on_pc(scene, count, on_the_pc, all_points)))
        if len(sums) != count:
            raise RuntimeError(f"{len(sums)} answers for {count} measurements")
        runs[name] = dict(weight_bytes=size, different_from_pc=different, average_instructions=float(instructions.mean()),
                          most_instructions=float(instructions.max()))
        print(f"{name:<32} {count} measurements, different from the PC: {different}, instructions on average "
              f"{instructions.mean() / 1e6:.2f} million, at most {instructions.max() / 1e6:.2f} million", flush=True)
    result = dict(chip="STM32H753, simulated with Renode", scene=scene.name, measurements=count,
                  points=int(scene.start[count]),
                  points_that_matter=int((np.abs(scene.points[:scene.start[count], 1]) < MAX_SIDE_M).sum()), runs=runs)
    (PROJECT_ROOT / "docs" / "radar_net_chip.json").write_text(json.dumps(result, indent=1), encoding="utf-8")


if __name__ == "__main__":
    main()
