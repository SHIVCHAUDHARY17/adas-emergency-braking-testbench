"""Static check of the C code with cppcheck, including the MISRA rules it knows. Writes docs/c_code.json.

    sudo apt install cppcheck
    python scripts/check_c_code.py
"""
import json
import sys

from brakeguard.bench.static_check import available, c_files, findings, fingerprint, load_reasons, sort_out, version
from brakeguard.config import PROJECT_ROOT


def main() -> int:
    if not available():
        print("cppcheck is not installed: sudo apt install cppcheck")
        return 2
    open_ones, used, not_needed = sort_out(findings(), load_reasons())
    for f in open_ones:
        print(f"OPEN  {f['file']}:{f['line']}  {f['rule']}  {f['text']}")
    for rule in not_needed:
        print(f"Reason not needed any more: {rule}")
    result = dict(version=fingerprint(), tool=version(), files=len(c_files()), open=len(open_ones), kept=used)
    (PROJECT_ROOT / "docs" / "c_code.json").write_text(json.dumps(result, indent=1) + "\n", encoding="utf-8")
    print(f"{result['files']} C files, {len(open_ones)} open findings, {sum(used.values())} kept for {len(used)} written reasons")
    return 1 if open_ones or not_needed else 0


if __name__ == "__main__":
    sys.exit(main())
