"""The test report in JUnit format."""
import copy
import json
import xml.etree.ElementTree as ET

from brakeguard.bench.junit import build, from_saved_results
from brakeguard.config import PROJECT_ROOT

SAVED = json.loads((PROJECT_ROOT / "docs" / "results.json").read_text(encoding="utf-8"))
LOOP = json.loads((PROJECT_ROOT / "docs" / "chip_in_the_loop.json").read_text(encoding="utf-8"))


def failed(root):
    return [c.get("name") for c in root.iter("testcase") if c.find("failure") is not None]


def test_saved_report_is_current_and_adds_up():
    report = from_saved_results()
    assert (PROJECT_ROOT / "docs" / "test_report.xml").read_bytes().replace(b"\r\n", b"\n") == report
    root = ET.fromstring(report)
    assert root.tag == "testsuites" and failed(root) == []
    for part in [root, *root]:
        assert int(part.get("tests")) == len(list(part.iter("testcase"))) > 0
        assert int(part.get("skipped")) == len(list(part.iter("skipped")))
    names = [(s.get("name"), c.get("name")) for s in root for c in s]
    assert len(set(names)) == len(names)  # test systems compare runs by name


def test_failures_are_reported():
    results, loop = copy.deepcopy(SAVED), copy.deepcopy(LOOP)
    results["requirements"][2]["passed"] = False
    results["faults"][0] |= dict(passed=False, mode_ms=None)
    loop["scenarios"][1]["different"] = 1       # another answer than the PC is a failure too
    loop["real"][3]["avoided"] = not loop["real"][3]["avoided_pc"]
    root = ET.fromstring(build(results, loop))
    assert len(failed(root)) == int(root.get("failures")) == 4
    assert root.find(".//failure[@message='not found']") is not None


def test_special_characters_survive():
    results = copy.deepcopy(SAVED)
    results["scenarios"][0]["name"] = 'Speed < 20 & "wet" ä'
    root = ET.fromstring(build(results))
    assert 'Speed < 20 & "wet" ä' in [c.get("name") for c in root.iter("testcase")]
