"""Test report as JUnit XML. Jenkins, GitLab, GitHub and many test systems in companies read this format.

It is made from the saved results, so the numbers are the same as in docs/report.html. Known gaps of the
safety file are "skipped" tests: everybody who opens the report can see what is not proved.
"""
import json
import xml.etree.ElementTree as ET

import yaml

from brakeguard.config import PROJECT_ROOT


def _read(name: str):
    file = PROJECT_ROOT / "docs" / f"{name}.json"
    return json.loads(file.read_text(encoding="utf-8")) if file.exists() else None


def _suite(name: str, cases: list[tuple[str, bool | None, str]]) -> ET.Element:
    """cases: name, passed (None: not tested), what was measured."""
    failures, skipped = sum(p is False for _, p, _ in cases), sum(p is None for _, p, _ in cases)
    suite = ET.Element("testsuite", name=name, tests=str(len(cases)), failures=str(failures), errors="0", skipped=str(skipped))
    for title, passed, measured in cases:
        case = ET.SubElement(suite, "testcase", classname=f"brakeguard.{name.lower().replace(' ', '_')}", name=title)
        if passed is None:
            ET.SubElement(case, "skipped", message=measured)
        elif not passed:
            ET.SubElement(case, "failure", message=measured)
        else:
            ET.SubElement(case, "system-out").text = measured
    return suite


def _speed(impact_kmh: float) -> str:
    return f"collision with {impact_kmh:.1f} km/h" if impact_kmh else "no collision"


def build(results: dict, loop: dict | None = None, robot: list | None = None, gaps: list | None = None) -> bytes:
    suites = [
        _suite("Requirements", [(f"{r['id']} {r['text']}", r["passed"], r["measured"]) for r in results["requirements"]]),
        _suite("Scenarios", [(r["name"], r["passed"], f"{r['runs']} runs, braked in {r['braked']}, worst run: "
                              f"{_speed(r['worst_impact_kmh'])}, without the function: {_speed(r['impact_without_kmh'])}")
                             for r in results["scenarios"]]),
        _suite("Faults", [(r["name"], r["passed"], "not found" if r["mode_ms"] is None else
                           f"\"{r['fault']}\" reported after {r['found_ms']} ms, safe mode after {r['mode_ms']} ms")
                          for r in results["faults"]])]
    if loop:
        suites += [
            _suite("Chip in the loop scenarios", [
                (r["name"], r["passed"] and r["different"] == 0,
                 f"{_speed(r['impact_kmh'])}, {r['steps']} decisions, {r['different']} different from the PC") for r in loop["scenarios"]]),
            _suite("Chip in the loop faults", [
                (r["name"], r["passed"] and r["different"] == 0,
                 f"found after {r['found_ms']} ms, {r['steps']} decisions, {r['different']} different from the PC") for r in loop["faults"]]),
            _suite("Chip in real traffic same as PC", [
                (f"{r['scene']} from {r['start_s']:g} s, {r['kind']}", r["avoided"] == r["avoided_pc"] and r["different"] == 0,
                 f"{_speed(r['impact_kmh'])}, without the function: {_speed(r['impact_without_kmh'])}") for r in loop["real"]])]
    if robot:
        suites.append(_suite("Robot", [(f"{r['text']}, {'with' if r['guarded'] else 'without'} the guard", r["passed"],
                                        f"closest {r['closest_m']:.2f} m, {'collision' if r['crash'] else 'no collision'}") for r in robot]))
    if gaps:
        suites.append(_suite("Known gaps", [(f"{g['id']} for {', '.join(g['hazards'])}", None, g["text"]) for g in gaps]))
    total = {k: str(sum(int(s.get(k)) for s in suites)) for k in ("tests", "failures", "errors", "skipped")}
    root = ET.Element("testsuites", name="adas-emergency-braking-testbench", **total)
    root.extend(suites)
    ET.indent(root)
    return ET.tostring(root, encoding="utf-8", xml_declaration=True) + b"\n"


def from_saved_results(results: dict | None = None) -> bytes:
    gaps = yaml.safe_load((PROJECT_ROOT / "safety" / "safety.yaml").read_text(encoding="utf-8"))["gaps"]
    return build(results or _read("results"), _read("chip_in_the_loop"), _read("robot"), gaps)
