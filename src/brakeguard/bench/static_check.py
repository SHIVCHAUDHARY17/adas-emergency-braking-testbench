"""Reads the C code without running it: bugs, and the MISRA rules that cppcheck can check.

cppcheck knows only a part of the MISRA rules, and it is not a certified tool. So "no open finding" does
not mean "follows MISRA". Every finding that stays needs a reason in safety/c_rules.yaml.
"""
import hashlib
import json
import shutil
import subprocess
import tempfile
import xml.etree.ElementTree as ElementTree
from collections import Counter
from pathlib import Path

import yaml

from brakeguard.config import PROJECT_ROOT

# (folders, their header files, also check the MISRA rules?)
PARTS = ((("controller/src",), ("controller/include",), True),
         (("neural", "firmware/src", "firmware/neural", "fmu"), ("controller/include", "neural", "firmware/include"), False))
REASONS = PROJECT_ROOT / "safety" / "c_rules.yaml"


def available() -> bool:
    return shutil.which("cppcheck") is not None


def version() -> str:
    return subprocess.run(["cppcheck", "--version"], capture_output=True, text=True, check=True).stdout.strip()


def c_files(root: Path = PROJECT_ROOT) -> list[Path]:
    folders = [f for sources, headers, _ in PARTS for f in sources + headers]
    return sorted({p for f in folders for p in (root / f).glob("*.[ch]")})


def fingerprint(root: Path = PROJECT_ROOT) -> str:
    """Changes with the C code and with the list of reasons."""
    digest = hashlib.sha256()
    for path in [*c_files(root), REASONS]:
        digest.update(path.read_bytes().replace(b"\r\n", b"\n"))
    return digest.hexdigest()[:10]


def _misra(folder: Path) -> str:
    """Settings of the MISRA check. The texts of the rules are not free, so each rule only gets its own number.

    Without this, all messages have the same text, and cppcheck shows only the first one of each line.
    """
    numbers = [f"{a}.{b}" for a in range(1, 23) for b in range(1, 23)]
    (folder / "rules.txt").write_text("Appendix A Summary of guidelines\n" + "\n".join(f"Rule {n} Required\nMISRA rule {n}" for n in numbers) + "\n")
    (folder / "misra.json").write_text(json.dumps(dict(script="misra.py", args=[f"--rule-texts={folder / 'rules.txt'}"])))
    return f"--addon={folder / 'misra.json'}"


def findings(root: Path = PROJECT_ROOT) -> list[dict]:
    result = []
    for folders, headers, misra in PARTS:
        with tempfile.TemporaryDirectory() as folder:
            report = Path(folder) / "report.xml"
            command = ["cppcheck", "--enable=warning,style,performance,portability", "--inconclusive", "--std=c99",
                       "--platform=unix32", "--quiet", "--xml", f"--output-file={report}", *(f"-I{i}" for i in headers)]
            subprocess.run(command + [_misra(Path(folder))] * misra + list(folders), cwd=root, check=True, capture_output=True)
            for error in ElementTree.parse(report).getroot().iter("error"):
                place = error.find("location")
                if place is not None:
                    result.append(dict(rule=error.get("id"), file=place.get("file"), line=int(place.get("line")), text=error.get("msg")))
    return result


def sort_out(found: list[dict], reasons: list[dict]) -> tuple[list[dict], dict[str, int], list[str]]:
    """Findings without a reason, how often each reason is used, and reasons that nobody needs any more."""
    used, open_ones = Counter(), []
    for f in found:
        fits = [r["rule"] for r in reasons if r["rule"] == f["rule"] and f["file"].startswith(r["where"])]
        used.update(fits[:1])
        if not fits:
            open_ones.append(f)
    return open_ones, dict(used), [r["rule"] for r in reasons if not used[r["rule"]]]


def load_reasons() -> list[dict]:
    return yaml.safe_load(REASONS.read_text(encoding="utf-8"))
