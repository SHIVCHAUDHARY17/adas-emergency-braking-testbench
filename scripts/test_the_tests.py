"""Put small bugs into the C code, one at a time, and count how many our tests notice. Linux only."""
import argparse
import json
from collections import Counter

from brakeguard.bench.mutation import explain, find_mutants, fingerprint, run_all
from brakeguard.config import PROJECT_ROOT


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--file", help="only this C file, for example aeb.c")
    parser.add_argument("--workers", type=int, default=2)
    parser.add_argument("--tests", nargs="*", help="only these test files (result is not saved)")
    args = parser.parse_args()
    mutants = [m for m in find_mutants() if args.file in (None, m.file)]
    rows = run_all(mutants, args.tests, args.workers)
    files = {}
    for name in sorted({m.file for m in mutants}):
        count = Counter(r["result"] for r in rows if r["file"] == name)
        files[name] = dict(bugs=count["found"] + count["missed"], found=count["found"], missed=count["missed"],
                           no_code=count["no code"], same=count["same"])
        print(f"{name}: {count['found']} of {count['found'] + count['missed']} bugs found "
              f"(not counted: {count['no code']} do not compile, {count['same']} change nothing)")
    missed = explain([dict(file=r["file"], line=r["line"], what=r["what"]) for r in rows if r["result"] == "missed"])
    unexplained = [m for m in missed if not m["why"]]
    print(f"{len(missed)} missed, {len(missed) - len(unexplained)} of them explained in safety/harmless_bugs.yaml")
    for m in unexplained:
        print(f"  missed: {m['file']}:{m['line']}  {m['what']}")
    if not args.file and not args.tests:
        out = PROJECT_ROOT / "docs" / "mutation.json"
        out.write_text(json.dumps(dict(version=fingerprint(), files=files, missed=missed), indent=1) + "\n",
                       encoding="utf-8")
        print(f"Saved: {out.relative_to(PROJECT_ROOT)}")


if __name__ == "__main__":
    main()
