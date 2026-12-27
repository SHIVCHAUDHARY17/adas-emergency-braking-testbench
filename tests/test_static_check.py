"""The static check of the C code: every finding needs a reason, and the saved result belongs to this code."""
import json
import shutil

import pytest

from brakeguard.bench.static_check import available, findings, fingerprint, load_reasons, sort_out
from brakeguard.config import PROJECT_ROOT

SAVED = json.loads((PROJECT_ROOT / "docs" / "c_code.json").read_text(encoding="utf-8"))


def test_saved_result_belongs_to_this_code():
    """If this fails: python scripts/check_c_code.py"""
    assert SAVED["version"] == fingerprint()
    assert SAVED["open"] == 0


def test_every_reason_is_used_and_explained():
    reasons = load_reasons()
    assert sorted(SAVED["kept"]) == sorted(r["rule"] for r in reasons)
    assert all(len(r["why"].split()) >= 10 and r["about"] for r in reasons)


def test_sorting():
    reasons = [dict(rule="a", where="controller/"), dict(rule="b", where="neural/")]
    found = [dict(rule="a", file="controller/src/x.c"), dict(rule="a", file="neural/x.c"), dict(rule="c", file="controller/src/x.c")]
    open_ones, used, not_needed = sort_out(found, reasons)
    assert open_ones == found[1:] and used == {"a": 1} and not_needed == ["b"]


@pytest.mark.skipif(not available(), reason="cppcheck is not installed")
def test_new_mistakes_are_found(tmp_path):
    """The same check, but with two mistakes put into the code: a missing bracket and a read behind the end."""
    for folder in ("controller", "neural", "firmware", "fmu"):
        shutil.copytree(PROJECT_ROOT / folder, tmp_path / folder)
    file = tmp_path / "controller" / "src" / "aeb.c"
    text = file.read_text(encoding="utf-8")
    assert text.count("uint8_t bytes[9];") == 1
    file.write_text(text.replace("uint8_t bytes[9];", "uint8_t bytes[8];")
                    + "\nint aeb_mistake(int a) { if (a > 1) a = 2; return a; }\n", encoding="utf-8")
    open_ones, _, _ = sort_out(findings(tmp_path), load_reasons())
    assert {"arrayIndexOutOfBounds", "misra-c2012-15.6"} <= {f["rule"] for f in open_ones}


@pytest.mark.skipif(not available(), reason="cppcheck is not installed")
def test_the_code_has_no_open_finding():
    open_ones, _, _ = sort_out(findings(), load_reasons())
    assert open_ones == []
