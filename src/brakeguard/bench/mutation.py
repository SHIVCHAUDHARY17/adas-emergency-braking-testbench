"""Do our tests notice a bug? Put one small bug into the C code, run the tests, and repeat.

A bug that no test notices is a hole in the tests. Every version of the code with one bug is
called a "mutant". Bugs that give exactly the same machine code are no bugs and are left out.
"""
import hashlib
import multiprocessing
import os
import re
import shutil
import subprocess
import tempfile
import time
from concurrent.futures import ThreadPoolExecutor
from dataclasses import asdict, dataclass
from pathlib import Path

import yaml

from brakeguard.config import PROJECT_ROOT
from brakeguard.controller import HEADERS, SOURCES, compiler

# The tests that belong to each file. A bug must be noticed by the tests of its own file.
TESTS_OF = {"aeb.c": ["tests/test_controller.py", "tests/test_controller_limits.py", "tests/test_bench.py"],
            "diag.c": ["tests/test_diagnostics_exact.py", "tests/test_diagnostics.py"],
            "xcp.c": ["tests/test_tuning_exact.py"]}
TESTS = [t for tests in TESTS_OF.values() for t in tests]
TIMEOUT_S = 40
# The program stops at once if it leaves an array, overflows a signed number and so on (gcc).
STOP_ON_ERROR = ["-fsanitize=undefined", "-fsanitize-undefined-trap-on-error"]

SWAPS = {">=": ">", "<=": "<", ">": ">=", "<": "<=", "==": "!=", "!=": "==", "&&": "||", "||": "&&",
         "<<": ">>", ">>": "<<", "+": "-", "-": "+", "*": "/", "/": "*", "&": "|", "|": "&", "++": "--", "--": "++"}
# Longest first. Operators need a blank on both sides, so pointers and signs are left alone.
OPERATOR = re.compile(r"(?<= )(>=|<=|==|!=|&&|\|\||<<|>>|[-+*/&|<>])(?= )|(?<=\w)(\+\+|--)")
NUMBER = re.compile(r"(?<![\w.])(0x[0-9A-Fa-f]+|\d+\.\d+|\d+)(u|f)?(?![\w.])")
CONDITION = re.compile(r"\bif \(")
STATEMENT = re.compile(r"(?<=[;{})])\s*((?:[a-z][\w>\[\].&*-]*(?:\s*[|+-]?=[^=;][^;]*|\+\+|\([^;]*\)))|return);")


@dataclass(frozen=True)
class Mutant:
    file: str
    line: int
    start: int
    end: int
    new: str
    what: str


def _only_code(text: str) -> str:
    """Comments, texts and preprocessor lines become blanks. All positions stay the same."""
    def blank(match):
        return re.sub(r"[^\n]", " ", match.group())
    text = re.sub(r"/\*.*?\*/|//[^\n]*|\"[^\"\n]*\"", blank, text, flags=re.S)
    return re.sub(r"^#[^\n]*", blank, text, flags=re.M)


def _closing(text: str, start: int) -> int:
    depth = 0
    for i in range(start, len(text)):
        depth += {"(": 1, ")": -1}.get(text[i], 0)
        if depth == 0:
            return i
    raise ValueError("no closing bracket")


def _changes(text: str):
    code = _only_code(text)
    for m in OPERATOR.finditer(code):
        yield m.start(), m.end(), SWAPS[m.group()], f"{m.group()} becomes {SWAPS[m.group()]}"
    for m in NUMBER.finditer(code):
        digits, suffix = m.group(1), m.group(2) or ""
        new = f"{float(digits) * 2 or 1.0}" if "." in digits else str(int(digits, 0) + 1)
        yield m.start(), m.end(), new + suffix, f"{m.group()} becomes {new}{suffix}"
    for word, other in (("true", "false"), ("false", "true")):
        for m in re.finditer(rf"\b{word}\b", code):
            yield m.start(), m.end(), other, f"{word} becomes {other}"
    for m in CONDITION.finditer(code):
        end = _closing(code, m.end() - 1)
        yield m.end(), end, f"!({text[m.end():end]})", f"if ({text[m.end():end]}) is turned around"
    for m in STATEMENT.finditer(code):
        yield m.start(1), m.end(1), "", f"'{' '.join(text[m.start(1):m.end(1)].split())}' is removed"


def find_mutants(files: list[Path] = SOURCES) -> list[Mutant]:
    result = []
    for file in files:
        text = file.read_text(encoding="utf-8")
        for start, end, new, what in sorted(_changes(text)):
            result.append(Mutant(file.name, text.count("\n", 0, start) + 1, start, end, new, what))
    return result


def build(folder: Path, name: str, mutant: Mutant | None) -> Path | None:
    """None if the changed code does not compile."""
    work = folder / name
    work.mkdir()
    for file in SOURCES:
        text = file.read_text(encoding="utf-8")
        if mutant and file.name == mutant.file:
            text = text[:mutant.start] + mutant.new + text[mutant.end:]
        (work / file.name).write_text(text, encoding="utf-8")
    command = compiler() + ["-std=c99", "-O2", "-ffp-contract=off", "-w", "-shared", "-fPIC", "-Wl,--build-id=none", *STOP_ON_ERROR,
                            f"-I{HEADERS[0].parent}", *(f.name for f in SOURCES), "-o", "aeb.so"]
    done = subprocess.run(command, cwd=work, capture_output=True)
    return work / "aeb.so" if done.returncode == 0 else None


def _run_tests(library: str, tests: list[str], outcome) -> None:
    os.environ["BRAKEGUARD_LIBRARY"] = library
    os.chdir(PROJECT_ROOT)
    null = os.open(os.devnull, os.O_WRONLY)
    os.dup2(null, 1)
    os.dup2(null, 2)
    import pytest

    first = []

    class Watch:
        def pytest_runtest_logreport(self, report):
            if report.failed and not first:
                first.append(report.nodeid)

        # The bug is so bad that the test file cannot even be loaded.
        def pytest_collectreport(self, report):
            if report.failed and not first:
                first.append(report.nodeid)

    code = pytest.main(["-x", "-q", "-p", "no:cacheprovider", *tests], plugins=[Watch()])
    outcome.put((int(code), first[0] if first else ""))


def judge(library: Path, tests: list[str]) -> tuple[str, str]:
    """("found", test) if a test fails, ("missed", "") if all pass. A crash or endless loop counts as found."""
    context = multiprocessing.get_context("fork")
    outcome = context.SimpleQueue()
    process = context.Process(target=_run_tests, args=(str(library), tests, outcome))
    process.start()
    process.join(TIMEOUT_S)
    if process.is_alive():
        process.kill()
        process.join()
        return "found", "endless loop"
    if outcome.empty():
        return "found", "program crash"
    code, test = outcome.get()
    if code == 0:
        return "missed", ""
    if not test:
        raise RuntimeError("The tests did not run")
    return "found", test


def explain(missed: list[dict]) -> list[dict]:
    """Add the reason from safety/harmless_bugs.yaml, or None if nobody has looked at this one yet."""
    known = yaml.safe_load((PROJECT_ROOT / "safety" / "harmless_bugs.yaml").read_text(encoding="utf-8"))
    code = {f.name: f.read_text(encoding="utf-8").splitlines() for f in SOURCES}
    result = []
    for m in missed:
        before, line = code[m["file"]][m["line"] - 2:m["line"]]
        reasons = [k["why"] for k in known if k["file"] == m["file"] and k["code"] in line and m["what"] in k["bugs"]
                   and k.get("line_before", "") in before]
        result.append(m | dict(why=reasons[0] if reasons else None))
    return result


def fingerprint(tests: list[str] = TESTS) -> str:
    """Changes when the C code or the tests change, so old results can be recognised."""
    files = [*SOURCES, *HEADERS, *(PROJECT_ROOT / t for t in tests)]
    return hashlib.sha256(b"".join(f.read_bytes().replace(b"\r\n", b"\n") for f in files)).hexdigest()[:10]


def run_all(mutants: list[Mutant], tests: list[str] | None = None, workers: int = 2, progress=print) -> list[dict]:
    # Imported here so that every child process starts with them and is fast.
    import cantools  # noqa: F401
    import numpy  # noqa: F401
    import pytest  # noqa: F401

    import brakeguard.bench.requirements  # noqa: F401

    folder = Path(tempfile.mkdtemp(prefix="mutants_"))
    try:
        original = build(folder, "original", None)
        if original is None or judge(original, tests or TESTS)[0] != "missed":
            raise RuntimeError("The tests must pass with the correct code first")
        machine_code = original.read_bytes()

        def one(job):
            number, mutant = job
            library = build(folder, str(number), mutant)
            if library is None:
                result = ("no code", "")
            elif library.read_bytes() == machine_code:
                result = ("same", "")
            else:
                result = judge(library, tests or TESTS_OF[mutant.file])
            shutil.rmtree(folder / str(number))
            return asdict(mutant) | dict(result=result[0], by=result[1])

        rows, start = [], time.time()
        with ThreadPoolExecutor(workers) as pool:
            for row in pool.map(one, enumerate(mutants)):
                rows.append(row)
                if len(rows) % 100 == 0:
                    progress(f"{len(rows)} of {len(mutants)}, {time.time() - start:.0f} s")
        return rows
    finally:
        shutil.rmtree(folder, ignore_errors=True)
