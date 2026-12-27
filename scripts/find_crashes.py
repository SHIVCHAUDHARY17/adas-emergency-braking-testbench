"""Searches for the smallest problems that make the function fail. Writes docs/crash_finder.json. About 3 minutes."""
import json

from brakeguard.bench.crash_finder import report
from brakeguard.bench.simulate import load_scenarios
from brakeguard.config import PROJECT_ROOT


def main() -> None:
    result = report(load_scenarios())
    (PROJECT_ROOT / "docs" / "crash_finder.json").write_text(json.dumps(result, indent=1), encoding="utf-8")
    print(f"{result['base']}, {result['runs']} simulated runs")
    for s in result["singles"]:
        limit = "never within the search range" if s["fails_at"] is None else f"{s['fails_at']:.2f} {s['unit']}"
        print(f"  {s['text']:<50} normal {s['normal']:g}, crash from {limit}")
    for c in result["combinations"]:
        print(f"  small combination, size {c['size']:.2f}, crash at {c['impact_kmh']:.1f} km/h: "
              + ", ".join(f"{k} {v:.2f}" for k, v in c["values"].items()))


if __name__ == "__main__":
    main()
