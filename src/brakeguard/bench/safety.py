"""Checks the safety file: every danger needs a goal, every goal requirements, every requirement a passed test."""
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ElementTree
from collections import Counter
from html import escape
from pathlib import Path

import yaml

from brakeguard.bench import mutation
from brakeguard.bench.report import STYLE, _mark, _table
from brakeguard.config import PROJECT_ROOT
from brakeguard.controller import HEADERS, SOURCES


def level(s: int, e: int, c: int) -> str:
    """The table in ISO 26262-3 follows this sum: 10 gives D, 9 C, 8 B, 7 A, less gives QM (normal quality)."""
    if not (1 <= s <= 3 and 1 <= e <= 4 and 1 <= c <= 3):
        raise ValueError(f"Rating out of range: S{s} E{e} C{c}")
    return {10: "D", 9: "C", 8: "B", 7: "A"}.get(s + e + c, "QM")


def load(path: Path = PROJECT_ROOT / "safety" / "safety.yaml") -> dict:
    text = path.read_text(encoding="utf-8")
    data = yaml.safe_load(text)
    # An entry with a wrong place in the file can become part of a text and disappear without an error.
    written = len(re.findall(r"^\s*- \{?id:", text, re.M))
    read = sum(len(data[part]) for part in ("hazards", "goals", "requirements", "gaps"))
    if written != read:
        raise ValueError(f"{path.name}: {written} entries are written, but only {read} are read")
    return data


def read_value(evidence: dict, root: Path = PROJECT_ROOT):
    value = json.loads((root / evidence["file"]).read_text(encoding="utf-8"))
    for key in evidence["value"].split("/"):
        value = value[int(key)] if isinstance(value, list) else value[key]
    return value


def _evidence(evidence: dict, root: Path) -> dict:
    try:
        value = read_value(evidence, root)
        passed = value < evidence["below"] if "below" in evidence else value == evidence["is"]
    except (OSError, KeyError, IndexError, TypeError):
        value, passed = "not found", False
    return dict(text=evidence["text"], file=evidence["file"], value=value, passed=bool(passed))


def test_results(junit: Path) -> dict[str, str]:
    """Result per test function. One failed version of a test makes the whole test fail."""
    worst = {}
    order = ("passed", "skipped", "failed")
    for case in ElementTree.parse(junit).getroot().iter("testcase"):
        name = case.get("classname").replace(".", "/") + ".py::" + case.get("name").split("[")[0]
        tags = {child.tag for child in case}
        result = "failed" if tags & {"failure", "error"} else "skipped" if "skipped" in tags else "passed"
        worst[name] = max(worst.get(name, "passed"), result, key=order.index)
    return worst


def functions_in_c() -> set[str]:
    pattern = re.compile(r"^[a-z][\w *]*?(\w+)\([^;]*\)\s*\{", re.M)
    return {f"{f.name}:{name}" for f in SOURCES for name in pattern.findall(f.read_text(encoding="utf-8"))}


def check(data: dict, tests: dict[str, str], root: Path = PROJECT_ROOT) -> dict:
    """Returns the rows for the report, and a list of problems. An empty list means everything is linked."""
    problems = []
    ids = [x["id"] for part in ("hazards", "goals", "requirements", "gaps") for x in data[part]]
    problems += [f"{i} is used twice" for i, n in Counter(ids).items() if n > 1]
    goals, hazards, code = {g["id"] for g in data["goals"]}, {h["id"] for h in data["hazards"]}, functions_in_c()

    for h in data["hazards"]:
        h["level"] = level(h["s"], h["e"], h["c"])
        if h["goal"] not in goals:
            problems.append(f"{h['id']}: goal {h['goal']} does not exist")
    order = ["QM", "A", "B", "C", "D"]
    for g in data["goals"]:
        g["level"] = max((h["level"] for h in data["hazards"] if h["goal"] == g["id"]), key=order.index, default=None)
        if g["level"] is None:
            problems.append(f"{g['id']}: no hazard needs this goal")
        if not any(g["id"] in r["goal"] for r in data["requirements"]):
            problems.append(f"{g['id']}: no requirement")
    for r in data["requirements"]:
        problems += [f"{r['id']}: goal {g} does not exist" for g in r["goal"] if g not in goals]
        problems += [f"{r['id']}: function {c} does not exist" for c in r["code"] if c not in code]
        r["test_results"] = {t: tests.get(t, "missing") for t in r["tests"]}
        problems += [f"{r['id']}: {t} {result}" for t, result in r["test_results"].items() if result != "passed"]
        r["evidence"] = [_evidence(e, root) for e in r.get("evidence", [])]
        problems += [f"{r['id']}: {e['text']}: {e['value']}" for e in r["evidence"] if not e["passed"]]
        if not r["tests"] and not r["evidence"]:
            problems.append(f"{r['id']}: no test and no measurement")
        r["passed"] = not any(p.startswith(f"{r['id']}:") for p in problems)
    for g in data["gaps"]:
        problems += [f"{g['id']}: hazard {h} does not exist" for h in g["hazards"] if h not in hazards]
        if "test" in g and tests.get(g["test"]) != "passed":
            problems.append(f"{g['id']}: {g['test']} {tests.get(g['test'], 'missing')}")
        if "evidence" in g:
            g["evidence"] = _evidence(g["evidence"], root)
            if not g["evidence"]["passed"]:
                problems.append(f"{g['id']}: the text no longer matches, now {g['evidence']['value']}")
    return dict(data, problems=problems)


def run_tests(folder: Path, *names: str, **environment) -> dict[str, str]:
    junit = folder / "tests.xml"
    subprocess.run([sys.executable, "-m", "pytest", "-q", "-p", "no:cacheprovider", f"--junitxml={junit}", *names],
                   cwd=PROJECT_ROOT, env=os.environ | environment, stdout=subprocess.DEVNULL, check=False)
    return test_results(junit)


def coverage() -> dict | None:
    """Lines, branches and conditions of the C code that the tests reach. Needs clang 18 with llvm-cov.

    Conditions are measured as MC/DC: every single part of an if must have decided the result once.
    """
    if not all(shutil.which(t) for t in ("clang", "llvm-cov", "llvm-profdata")):
        return None
    folder = Path(tempfile.mkdtemp(prefix="coverage_"))
    try:
        library = folder / "aeb.so"
        done = subprocess.run(["clang", "-std=c99", "-O0", "-shared", "-fPIC", "-fprofile-instr-generate",
                               "-fcoverage-mapping", "-fcoverage-mcdc", f"-I{HEADERS[0].parent}", *map(str, SOURCES),
                               "-o", str(library)], capture_output=True)
        if done.returncode:
            return None
        run_tests(folder, *mutation.TESTS, BRAKEGUARD_LIBRARY=str(library), LLVM_PROFILE_FILE=str(folder / "%p.profraw"))
        subprocess.run(["llvm-profdata", "merge", *map(str, folder.glob("*.profraw")), "-o", str(folder / "all")],
                       check=True, capture_output=True)
        text = subprocess.run(["llvm-cov", "export", str(library), f"-instr-profile={folder / 'all'}"],
                              check=True, capture_output=True, text=True).stdout
        result = {}
        for file in json.loads(text)["data"][0]["files"]:
            if file["filename"].endswith(".c"):
                result[Path(file["filename"]).name] = {
                    kind: [file["summary"][kind]["covered"], file["summary"][kind]["count"]]
                    for kind in ("lines", "branches", "mcdc")}
        return result
    finally:
        shutil.rmtree(folder, ignore_errors=True)


def page(result: dict, covered: dict | None, bugs: dict | None) -> str:
    e = escape
    requirements = result["requirements"]
    passed = sum(r["passed"] for r in requirements)
    parts = [f"<h1>ADAS Emergency Braking Test Bench: safety file</h1><p>What can go wrong, what we require, and which test proves it. "
             f"Every link on this page is checked by a script. The numbers come from the last run.</p>"
             f"<p class=soft>This is a learning project. It follows ideas from ISO 26262 and ISO 21448, but no safety "
             f"expert has reviewed the ratings, and it is no proof of conformity.</p><div class=tiles>"
             f"<div class=card>Requirements proved<b>{passed} of {len(requirements)}</b></div>"
             f"<div class=card>Broken links<b>{len(result['problems'])}</b></div>"
             f"<div class=card>Known open gaps<b>{len(result['gaps'])}</b></div>"]
    if bugs:
        total, found = (sum(f[k] for f in bugs["files"].values()) for k in ("bugs", "found"))
        parts.append(f"<div class=card>Bugs on purpose that tests noticed<b>{found} of {total}</b></div>")
    parts.append("</div>")
    if result["problems"]:
        parts.append("<h2>Problems</h2><div class=card><ul>" + "".join(f"<li class=fail>{e(p)}" for p in result["problems"])
                     + "</ul></div>")
    parts.append("<h2>1. Dangers</h2><p>S: how bad, E: how often, C: how hard to avoid. D is the strictest level, "
                 "QM means normal quality work.</p><div class=card>" + _table(
                     ["", "What goes wrong", "Harm", "Rating", "Level", "Why", "Goal"],
                     [[h["id"], e(h["what"]), e(h["harm"]), f"S{h['s']}&nbsp;E{h['e']}&nbsp;C{h['c']}",
                       f"<b>{h['level']}</b>", f"<span class=soft>{e(h['why'])}</span>", h["goal"]]
                      for h in result["hazards"]]) + "</div>")
    parts.append("<h2>2. Safety goals</h2><div class=card>" + _table(
        ["", "Goal", "Level", "Safe state"],
        [[g["id"], e(g["text"]), f"<b>{g['level']}</b>", e(g["safe_state"])] for g in result["goals"]]) + "</div>")

    def proof(r):
        lines = [f"{e(t.split('::')[1].removeprefix('test_').replace('_', ' '))}"
                 f"{'' if x == 'passed' else f' <span class=fail>{x}</span>'}" for t, x in r["test_results"].items()]
        lines += [f"<b>{_short(x['value'])}</b> {e(x['text'])}" for x in r["evidence"]]
        return "<br>".join(lines)

    parts.append("<h2>3. Requirements and their proof</h2><div class=card>" + _table(
        ["", "Requirement", "Goal", "Code", "Tests and measurements", ""],
        [[r["id"], e(r["text"]), ", ".join(r["goal"]), "<br>".join(e(c.split(":")[1]) for c in r["code"]) or "chip hardware",
          proof(r), _mark(r["passed"])] for r in requirements]) + "</div>")
    parts.append("<h2>4. Open gaps</h2><p>These dangers are not solved.</p><div class=card>" + _table(
        ["", "Gap", "Danger", "Plan"],
        [[g["id"].replace("GAP", "Gap&nbsp;"), e(g["text"]), ", ".join(g["hazards"]), e(g["plan"])]
         for g in result["gaps"]]) + "</div>")
    parts.append("<h2>5. How good are the tests?</h2>")
    if covered:
        parts.append("<p>How much of the C code the tests reach. MC/DC means that every single part of an "
                     "<code>if</code> has decided the result at least once. ISO 26262 recommends it for the highest level.</p>"
                     "<div class=card>" + _table(
                         ["File", "Lines", "Branches", "MC/DC"],
                         [[name] + [f"{c[k][0]} of {c[k][1]} ({100 * c[k][0] / c[k][1]:.0f} %)"
                                    for k in ("lines", "branches", "mcdc")] for name, c in covered.items()])
                     + f"<p class=soft>{e(result['coverage_note'])}</p></div>")
    if bugs:
        parts.append("<p>Reaching a line does not mean that a test would notice a mistake in it. So a script puts one small "
                     "bug into the code, runs the tests, and repeats this for every place.</p><div class=card>" + _table(
                         ["File", "Bugs", "Noticed", "Missed"],
                         [[name, f["bugs"], f"{f['found']} ({100 * f['found'] / f['bugs']:.0f} %)", f["missed"]]
                          for name, f in bugs["files"].items()], {1, 2, 3}) + "</div>")
        rows = [[f"{m['file']}:{m['line']}", f"<code>{e(m['what'])}</code>",
                 e(m["why"]) if m["why"] else "<span class=fail>not explained</span>"] for m in bugs["missed"]]
        parts.append(f"<details><summary>All {len(rows)} missed bugs, and why they are harmless</summary><div class=card>"
                     + _table(["Place", "Bug", "Why it is harmless"], rows) + "</div></details>")
    return (f"<!doctype html><html lang=en><meta charset=utf-8><meta name=viewport content='width=device-width'>"
            f"<title>ADAS Emergency Braking Test Bench: safety file</title><style>{STYLE}td{{vertical-align:top}}main{{max-width:1160px}}</style>"
            f"<main>{''.join(parts)}</main></html>")


def _short(value) -> str:
    if value is True:
        return "✓"
    return f"{value:.1f}" if isinstance(value, float) else escape(str(value))
