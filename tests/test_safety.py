"""The checker of the safety file must notice every kind of broken link."""
import copy

import pytest

from brakeguard.bench import mutation, safety
from brakeguard.controller import SOURCES


@pytest.fixture(scope="module")
def data():
    return safety.load()


def all_passed(data):
    names = {t for r in data["requirements"] for t in r["tests"]} | {g["test"] for g in data["gaps"] if "test" in g}
    return {n: "passed" for n in names}


def test_levels_of_the_standard():
    assert [safety.level(3, 4, 3), safety.level(3, 4, 2), safety.level(2, 4, 2), safety.level(1, 4, 2),
            safety.level(3, 1, 2)] == ["D", "C", "B", "A", "QM"]
    with pytest.raises(ValueError):
        safety.level(0, 4, 3)


def test_the_real_file_is_complete(data):
    assert safety.check(copy.deepcopy(data), all_passed(data))["problems"] == []


@pytest.mark.parametrize("damage, message", [
    (lambda d, t: t.update({d["requirements"][0]["tests"][0]: "failed"}), "failed"),
    (lambda d, t: t.pop(d["requirements"][0]["tests"][0]), "missing"),
    (lambda d, t: d["requirements"][0].update(code=["aeb.c:old_name"]), "does not exist"),
    (lambda d, t: d["requirements"][0].update(tests=[]), "no test"),
    (lambda d, t: d["hazards"][0].update(goal="G9"), "does not exist"),
    (lambda d, t: d["goals"].append(dict(id="G9", text="", safe_state="")), "no requirement"),
    (lambda d, t: d["gaps"][0].update(id="H1"), "used twice"),
    (lambda d, t: d["requirements"][2]["evidence"][0].update({"is": 5}), "false brakings"),
    (lambda d, t: d["requirements"][2]["evidence"][0].update(value="real/nothing"), "not found"),
])
def test_every_broken_link_is_reported(data, damage, message):
    broken, tests = copy.deepcopy(data), all_passed(data)
    damage(broken, tests)
    assert any(message in p for p in safety.check(broken, tests)["problems"])


def test_an_entry_that_disappears_is_reported(tmp_path, data):
    """This happened: two requirements stood behind a text block and were silently ignored."""
    file = tmp_path / "safety.yaml"
    text = (safety.PROJECT_ROOT / "safety" / "safety.yaml").read_text(encoding="utf-8")
    file.write_text(text.replace("requirements:\n", "note: >\n  Text.\n\n  - id: SR99\n\nrequirements:\n", 1), encoding="utf-8")
    with pytest.raises(ValueError, match="only"):
        safety.load(file)


def test_bugs_are_put_into_code_only(tmp_path):
    file = tmp_path / "a.c"
    file.write_text('/* a > b, 7 */\n#define X 5\nint f(int a) {\n    if (a > 3) return 1; // 9\n    b = a;\n    p("8 > 9");\n}\n')
    found = {(m.line, m.what) for m in mutation.find_mutants([file])}
    assert found == {(4, "> becomes >="), (4, "3 becomes 4"), (4, "1 becomes 2"), (4, "if (a > 3) is turned around"),
                     (5, "'b = a' is removed"), (6, "'p(\"8 > 9\")' is removed")}


def test_every_reason_belongs_to_a_line_that_exists():
    import yaml
    known = yaml.safe_load((safety.PROJECT_ROOT / "safety" / "harmless_bugs.yaml").read_text(encoding="utf-8"))
    code = {f.name: f.read_text(encoding="utf-8") for f in SOURCES}
    assert all(k["code"] in code[k["file"]] for k in known)
