"""Runs all checks and writes docs/results.json, docs/report.html and docs/test_report.xml.

    python scripts/run_bench.py            simulation, faults and the 10 or 850 real scenes, if extracted
    python scripts/run_bench.py --no-real  without real driving data, the report goes to outputs/
"""
import argparse
import json
import time
from datetime import date

from brakeguard.bench import requirements as req
from brakeguard.bench.report import build
from brakeguard.bench.simulate import load_scenarios, run
from brakeguard.bench.junit import from_saved_results
from brakeguard.config import PROJECT_ROOT
from brakeguard.controller import load_limits

SWEEP = [3.0, 4.0, 5.0, 6.0, 7.0, 8.0]
LIMITS_TEXT = [
    "The 850 scenes use human labels for the vehicles ahead. Real radar and camera run only on the 10 small scenes.",
    "With real sensors, about four in ten labelled vehicles are missed. This is not good enough for a product.",
    "Recorded scenes contain no crash. Avoiding crashes is tested in simulation and with what-if runs.",
    "The simulation is one lane, dry road and a simple brake model.",
    "Scenarios are inspired by UN Regulation 152. This is not a compliance test.",
    "The microcontroller is simulated. No real vehicle and no real board was used.",
]


def rounded(value):
    """Windows and Linux differ in the 15th digit. Nine digits after the point are the same on both."""
    if isinstance(value, float):
        return round(value, 9)
    if isinstance(value, dict):
        return {k: rounded(v) for k, v in value.items()}
    return [rounded(v) for v in value] if isinstance(value, (list, tuple)) else value


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--no-real", action="store_true")
    parser.add_argument("--minutes", type=float, default=1e9, help="stop earlier; the next call continues")
    args = parser.parse_args()
    until = time.time() + args.minutes * 60
    setup, limits = load_scenarios(), load_limits()

    scenarios = req.check_scenarios(setup)
    fault_rows = req.check_faults(setup)
    blind = req.check_blind_radar(setup)
    repeatable = req.repeatable(setup)

    real, sweep = None, []
    extracted = [PROJECT_ROOT / "outputs" / f"scenes_{v}.npz" for v in ("v1.0-trainval", "v1.0-mini")]
    source = next((p for p in extracted if p.exists()), None)
    if source and not args.no_real:
        from brakeguard.bench.real_driving import evaluate
        real = evaluate(source, SWEEP, until=until)
        if real is None:
            return
    if real:
        hard = [s for s in setup["scenarios"] if s["kind"] == "hard"]
        brakes_hard = next(s for s in hard if s["gap_m"] == 12)
        for limit in SWEEP:
            changed = load_limits(brake_threshold=limit)
            impacts = [run(brakes_hard, setup, changed, seed=s).impact_kmh for s in range(1, 21)]
            warnings, brakings = real["all"]["sweep"][str(limit)]
            sweep.append(dict(limit=limit, false_brakings=brakings, warnings=warnings,
                              hard_impact_kmh=sum(impacts) / len(impacts)))

    must_avoid = [r for r in scenarios if r["kind"] == "must_avoid"]
    quiet = [r for r in scenarios if r["kind"] == "must_ignore"]
    shortest = min(r["shortest_warn_lead_s"] for r in must_avoid)
    lost = [r for r in fault_rows if "silent" in r["name"]]
    unseen = [r for r in fault_rows if r["fault"] == "radar blind"]
    wrong = [r for r in fault_rows if r not in lost and r not in unseen]
    rows = [
        dict(id="R1", text=f"Warn at least {req.MIN_WARN_LEAD_S} s before braking when there is enough time",
             measured=f"shortest warning time {shortest:.2f} s", passed=shortest >= req.MIN_WARN_LEAD_S),
        dict(id="R2", text="Avoid the crash with a stopped or slower car up to 60 km/h",
             measured=f"{sum(r['avoided'] for r in must_avoid)} of {sum(r['runs'] for r in must_avoid)} runs avoided",
             passed=all(r["passed"] for r in must_avoid)),
        dict(id="R3", text="Do not brake during normal driving",
             measured=(f"{real['all']['brakings']} brakings in {real['all']['km']:.1f} real km, " if real else "")
             + f"{sum(r['braked'] for r in quiet)} in {sum(r['runs'] for r in quiet)} simulated runs",
             passed=all(r["passed"] for r in quiet) and (not real or real["all"]["brakings"] == 0)),
        dict(id="R4", text=f"Missing messages: report and go to a safe mode within {req.MAX_DETECTION_MS} ms",
             measured=f"{sum(r['passed'] for r in lost)} of {len(lost)} faults, slowest {max(r['mode_ms'] or 9999 for r in lost)} ms",
             passed=all(r["passed"] for r in lost)),
        dict(id="R5", text=f"Wrong checksum, frozen counter or frozen radar values: report and go to a safe mode within {req.MAX_DETECTION_MS} ms",
             measured=f"{sum(r['passed'] for r in wrong)} of {len(wrong)} faults, slowest {max(r['mode_ms'] or 9999 for r in wrong)} ms",
             passed=all(r["passed"] for r in wrong)),
        dict(id="R6", text="Same input gives the same output",
             measured=f"{len(scenarios)} scenarios run twice, all output bytes compared", passed=repeatable),
        dict(id="R7", text=f"Blind radar: report within {req.MAX_BLIND_MS} ms if the camera sees a vehicle up to 50 m ahead",
             measured=f"{sum(r['passed'] for r in unseen)} of {len(unseen)} faults, {max(r['mode_ms'] or 9999 for r in unseen)} ms",
             passed=all(r["passed"] for r in unseen)),
    ]

    shown = next(s for s in setup["scenarios"] if s["kind"] == "must_avoid" and s["ego_kmh"] == 50)
    with_it, without = run(shown, setup), run(shown, setup, enabled=False)
    for r in scenarios:
        r.pop("example")
    sensor_file = PROJECT_ROOT / "docs" / "sensor_results.json"  # from scripts/evaluate_sensors.py
    sensors = json.loads(sensor_file.read_text(encoding="utf-8")) if sensor_file.exists() else None
    what_if_file = PROJECT_ROOT / "docs" / "what_if.json"  # from scripts/run_what_if.py
    what_if = json.loads(what_if_file.read_text(encoding="utf-8")) if what_if_file.exists() else None
    finder_file = PROJECT_ROOT / "docs" / "crash_finder.json"  # from scripts/find_crashes.py
    finder = json.loads(finder_file.read_text(encoding="utf-8")) if finder_file.exists() else None
    chip_file = PROJECT_ROOT / "docs" / "virtual_ecu.json"  # from scripts/run_virtual_ecu.py
    chip = json.loads(chip_file.read_text(encoding="utf-8")) if chip_file.exists() else None
    robot_file = PROJECT_ROOT / "docs" / "robot.json"  # from ros2/run_scenarios.py
    robot = json.loads(robot_file.read_text(encoding="utf-8")) if robot_file.exists() else None
    results = dict(created=date.today().isoformat(), limits=limits, requirements=rows, scenarios=scenarios,
                   faults=fault_rows, blind_radar=blind, real=real, sweep=sweep, sensors=sensors, what_if=what_if, crash_finder=finder, virtual_ecu=chip, robot=[{k: v for k, v in r.items() if k != "trace"} for r in robot or []],
                   limits_text=LIMITS_TEXT)
    # Without the dataset, the saved results with real driving stay as they are.
    docs = PROJECT_ROOT / ("docs" if real else "outputs")
    docs.mkdir(exist_ok=True)
    (docs / "results.json").write_text(json.dumps(rounded(results), indent=1), encoding="utf-8", newline="\n")
    (docs / "test_report.xml").write_bytes(from_saved_results(results))
    results["example"] = {"with": with_it.trace, "without": without.trace,
                          "warn_s": with_it.first_warn_s, "brake_s": with_it.first_brake_s}
    (docs / "report.html").write_text(build(results), encoding="utf-8", newline="\n")

    for r in rows:
        print(f"{r['id']}  {'PASS' if r['passed'] else 'FAIL'}  {r['measured']}")
    if real:
        for name in ("training", "validation"):
            print(f"{name}: {real[name]['scenes']} scenes, {real[name]['km']:.1f} km, "
                  f"{real[name]['warnings']} warnings, {real[name]['brakings']} brakings, "
                  f"{real[name]['false_faults']} scenes with a false fault report")
        print(f"with people as targets: {real['all']['with_people'][1]} false brakings, "
              f"{real['all']['with_people'][0]} warnings")
        for grip, (warnings, brakings) in real["all"]["wrong_grip"].items():
            print(f"road value wrongly says {grip} m/s2: {brakings} false brakings, {warnings} warnings")
        for r in sweep:
            print(f"limit {r['limit']:g}: {r['false_brakings']} false brakings, "
                  f"{r['warnings']} warnings, collision speed {r['hard_impact_kmh']:.1f} km/h")
    print(f"Report: {docs.name}/report.html")
    raise SystemExit(0 if all(r["passed"] for r in rows) else 1)


if __name__ == "__main__":
    main()
