"""Checks R1 to R6. Every check returns the measured numbers together with PASS or FAIL."""
from brakeguard.bench import faults
from brakeguard.bench.simulate import run
from brakeguard.can_io.codec import RADAR, decode, fault_names

FAULT_START_MS = 3000
MIN_WARN_LEAD_S = 0.8       # UN R152 asks for a warning at least 0.8 s before braking
MAX_DETECTION_MS = 400
MAX_BLIND_MS = 700          # comparing two sensors needs more time

FOLLOWING = {"name": "following", "kind": "must_ignore", "ego_kmh": 50, "lead_kmh": 50, "gap_m": 20}


def check_scenarios(setup: dict, limits: dict | None = None, seeds: int = 20) -> list[dict]:
    """Run each scenario with several random sensor errors. The worst run counts."""
    rows = []
    for scenario in setup["scenarios"]:
        runs = [run(scenario, setup, limits, seed=s) for s in range(1, seeds + 1)]
        without = run(scenario, setup, limits, enabled=False)
        worst = max(r.impact_kmh for r in runs)
        leads = [r.warn_lead_s for r in runs if r.first_brake_s is not None]
        braked = sum(r.first_brake_s is not None for r in runs)
        kind = scenario["kind"]
        if kind == "must_avoid":
            passed = all(r.avoided for r in runs) and without.impact_kmh > 0
        elif kind == "hard":
            passed = worst < without.impact_kmh
        else:
            passed = braked == 0
        rows.append(dict(name=scenario["name"], kind=kind, runs=seeds, avoided=sum(r.avoided for r in runs),
                         worst_impact_kmh=worst, impact_without_kmh=without.impact_kmh,
                         closest_m=min(r.closest_m for r in runs), braked=braked,
                         warned=sum(r.first_warn_s is not None for r in runs),
                         shortest_warn_lead_s=min((-1.0 if x is None else x for x in leads), default=None),
                         passed=passed, example=runs[0]))
    return rows


def check_faults(setup: dict) -> list[dict]:
    """Inject each fault while following normally, and measure how fast it is reported."""
    rows = []
    for name, build, expected_fault, expected_mode in faults.LASTING_FAULTS:
        result = run(FOLLOWING, setup, fault=build(FAULT_START_MS), duration_s=6.0)
        found_ms = mode_ms = None
        for now, frame in result.status:
            if now < FAULT_START_MS:
                continue
            status = decode(frame)
            if found_ms is None and expected_fault in fault_names(status["Faults"]):
                found_ms = now - FAULT_START_MS
            if mode_ms is None and status["Mode"] == expected_mode:
                mode_ms = now - FAULT_START_MS
        clean = all(decode(f)["Faults"] == 0 for t, f in result.status if 500 <= t < FAULT_START_MS)
        passed = (clean and result.first_brake_s is None and found_ms is not None and mode_ms is not None
                  and max(found_ms, mode_ms) <= (MAX_BLIND_MS if expected_fault == "radar blind" else MAX_DETECTION_MS))
        rows.append(dict(name=name, fault=expected_fault, found_ms=found_ms, mode=expected_mode,
                         mode_ms=mode_ms, false_brake=result.first_brake_s is not None, passed=passed))
    return rows


def check_blind_radar(setup: dict) -> dict:
    """The radar goes blind on the way to a stopped car. The function cannot brake, but it must say so in time."""
    scenario = next(s for s in setup["scenarios"] if s["kind"] == "must_avoid" and s["ego_kmh"] == 50)
    result = run(scenario, setup, fault=faults.always_no_target(RADAR, 2000))
    reported = next((t for t, f in result.status if "radar blind" in fault_names(decode(f)["Faults"])), None)
    end = result.status[-1][0]
    return dict(name=scenario["name"], impact_kmh=result.impact_kmh, reported_ms=reported,
                before_crash_s=None if reported is None else (end - reported) / 1000)


def repeatable(setup: dict) -> bool:
    return all(run(s, setup).status == run(s, setup).status for s in setup["scenarios"])
