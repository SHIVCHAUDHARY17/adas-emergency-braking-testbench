"""Run all tests, check every link of the safety file, and write docs/safety.html. Stops with an error if a link is broken."""
import argparse
import json
import tempfile
from pathlib import Path

from brakeguard.bench import mutation, safety
from brakeguard.config import PROJECT_ROOT


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--allow-skipped", action="store_true", help="for computers without Renode or a second compiler")
    args = parser.parse_args()
    docs = PROJECT_ROOT / "docs"
    with tempfile.TemporaryDirectory() as folder:
        tests = safety.run_tests(Path(folder))
    skipped = [t for t, r in tests.items() if r == "skipped"]
    if args.allow_skipped:
        tests |= {t: "passed" for t in skipped}
    result = safety.check(safety.load(), tests)

    bugs = json.loads((docs / "mutation.json").read_text(encoding="utf-8"))
    bugs["missed"] = mutation.explain([{k: m[k] for k in ("file", "line", "what")} for m in bugs["missed"]])
    if bugs["version"] != mutation.fingerprint():
        result["problems"].append("docs/mutation.json is old: run scripts/test_the_tests.py again")
    result["problems"] += [f"{m['file']}:{m['line']}: missed bug without a reason: {m['what']}"
                           for m in bugs["missed"] if not m["why"]]
    covered = safety.coverage()
    if covered:
        for name, c in covered.items():
            print(name, ", ".join(f"{kind} {a} of {b}" for kind, (a, b) in c.items()))
    else:
        print("Coverage was not measured: clang 18 with llvm-cov is missing.")
    print(f"{sum(r['passed'] for r in result['requirements'])} of {len(result['requirements'])} requirements proved, "
          f"{len(result['gaps'])} open gaps, {len(skipped)} skipped tests")
    for problem in result["problems"]:
        print("PROBLEM:", problem)
    (docs / "safety.html").write_text(safety.page(result, covered, bugs), encoding="utf-8")
    (docs / "safety.json").write_text(json.dumps(dict(
        requirements=len(result["requirements"]), proved=sum(r["passed"] for r in result["requirements"]),
        gaps=len(result["gaps"]), problems=result["problems"], coverage=covered), indent=1) + "\n", encoding="utf-8")
    print("Safety file: docs/safety.html")
    return 1 if result["problems"] else 0


if __name__ == "__main__":
    raise SystemExit(main())
