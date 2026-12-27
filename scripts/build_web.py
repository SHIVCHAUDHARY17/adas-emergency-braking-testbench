"""Compiles the C controller for the browser and builds docs/demo.html as one file."""
import base64
import json
import os
import subprocess
import sys
from pathlib import Path

from brakeguard.bench.simulate import load_scenarios
from brakeguard.config import PROJECT_ROOT
from brakeguard.controller import load_limits

EXPORTS = ["web_floats", "web_counts", "web_input", "web_output", "web_init", "web_receive", "web_step", "web_checksum"]


def compile_wasm(target: Path) -> bytes:
    """Needs the pip package ziglang, which contains a C compiler for WebAssembly."""
    target.parent.mkdir(parents=True, exist_ok=True)
    command = [sys.executable, "-m", "ziglang", "cc", "-target", "wasm32-wasi", "-mexec-model=reactor", "-O2", "-ffp-contract=off", "-s",
               "-std=c99", f"-I{PROJECT_ROOT / 'controller' / 'include'}", str(PROJECT_ROOT / "web" / "aeb_web.c"),
               str(PROJECT_ROOT / "controller" / "src" / "aeb.c"), "-o", str(target)]
    command += [f"-Wl,--export={name}" for name in EXPORTS]
    subprocess.run(command, check=True, env=dict(os.environ))
    return target.read_bytes()


def main() -> None:
    web = PROJECT_ROOT / "web"
    setup = load_scenarios()
    data = dict(wasm=base64.b64encode(compile_wasm(PROJECT_ROOT / "build" / "aeb.wasm")).decode(),
                limits=load_limits(), setup=dict(sensors=setup["sensors"], vehicle=setup["vehicle"]),
                whatIf=json.loads((PROJECT_ROOT / "docs" / "what_if.json").read_text(encoding="utf-8")))
    page = (web / "page.html").read_text(encoding="utf-8")
    page = page.replace("/*DATA*/", "const DATA = " + json.dumps(data) + ";")
    page = page.replace("/*SIM*/", (web / "sim.js").read_text(encoding="utf-8"))
    (PROJECT_ROOT / "docs" / "demo.html").write_text(page, encoding="utf-8")
    print(f"docs/demo.html, {len(page) // 1024} KB")


if __name__ == "__main__":
    main()
