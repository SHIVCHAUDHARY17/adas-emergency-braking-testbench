"""The presentation page must show the current results, and its code must run."""
import json
import re
import shutil
import subprocess

import pytest

from brakeguard.config import PROJECT_ROOT
from scripts.build_tour import check_example, collect


def test_the_example_is_calculated_by_the_real_code():
    check_example()


def test_numbers_come_from_the_result_files():
    data = collect()
    kinds = json.loads((PROJECT_ROOT / "docs" / "what_if.json").read_text(encoding="utf-8"))["with crossing prediction"]["kinds"]
    assert data["versions"][-1]["prevented"] == kinds["all"]["avoided"] and data["crashes"] == kinds["all"]["crashes"]
    assert [v["prevented"] for v in data["versions"]] == sorted(v["prevented"] for v in data["versions"])
    assert len(data["robot"]) == 6 and all(len(r["trace"]) > 50 for r in data["robot"])


@pytest.mark.skipif(shutil.which("node") is None, reason="needs Node.js")
def test_script_has_no_syntax_error(tmp_path):
    page = (PROJECT_ROOT / "web" / "tour.html").read_text(encoding="utf-8")
    for i, script in enumerate(re.findall(r"<script>(.*?)</script>", page, re.S)):
        file = tmp_path / f"{i}.js"
        file.write_text(script, encoding="utf-8")
        subprocess.run(["node", "--check", str(file)], check=True)
