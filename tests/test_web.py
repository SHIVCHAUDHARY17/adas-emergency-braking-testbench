"""The web page must behave exactly like the Python simulation, message by message."""
import importlib.util
import json
import shutil
import subprocess

import pytest

from brakeguard.bench import faults
from brakeguard.bench.simulate import load_scenarios, run
from brakeguard.can_io.codec import CAMERA, RADAR
from brakeguard.config import PROJECT_ROOT
from brakeguard.controller import load_limits

pytestmark = pytest.mark.skipif(shutil.which("node") is None or importlib.util.find_spec("ziglang") is None,
                                reason="needs Node.js and the ziglang package")

RUNNER = """
const fs = require('fs'); const { Simulation } = require(process.argv[2]);
const jobs = JSON.parse(fs.readFileSync(0));
WebAssembly.instantiate(fs.readFileSync(process.argv[3]), { wasi_snapshot_preview1: new Proxy({}, { get: () => () => 0 }) })
  .then(({ instance }) => console.log(JSON.stringify(jobs.cases.map(({ scenario, options }) => {
    const s = new Simulation(instance.exports, jobs.setup, jobs.limits, scenario, options), frames = [], status = [];
    s.onFrame = (now, id, data) => frames.push([now, id, Buffer.from(data).toString('hex')]);
    while (!s.done) { s.step(); status.push(Buffer.from(s.status).toString('hex')); }
    return { frames, status, impact: s.impact, warn: s.warnAt, brake: s.brakeAt };
  }))));
"""
FAULTS = {"radar_silent": lambda t: faults.silent(RADAR, t), "camera_silent": lambda t: faults.silent(CAMERA, t),
          "radar_corrupt": lambda t: faults.corrupt(RADAR, t), "radar_frozen": lambda t: faults.stuck_values(RADAR, t),
          "radar_blind": lambda t: faults.always_no_target(RADAR, t)}


@pytest.fixture(scope="module")
def wasm(tmp_path_factory):
    from scripts.build_web import compile_wasm

    path = tmp_path_factory.mktemp("web") / "aeb.wasm"
    compile_wasm(path)
    return path


def in_browser_code(wasm, cases, setup):
    runner = wasm.parent / "run.js"
    runner.write_text(RUNNER)
    job = dict(setup=setup, limits=load_limits(), cases=cases)
    out = subprocess.run(["node", str(runner), str(PROJECT_ROOT / "web" / "sim.js"), str(wasm)],
                         input=json.dumps(job), capture_output=True, text=True, check=True)
    return json.loads(out.stdout)


def test_a_late_crash_is_not_missed(wasm):
    """At 20 km/h and 95 m the crash comes after 17 s. The page once showed "no crash" here."""
    scenario = dict(ego_kmh=20, lead_kmh=0, gap_m=95)
    short, enough = in_browser_code(wasm, [dict(scenario=scenario, options=dict(enabled=False, duration_ms=d))
                                           for d in (16000, 32000)], load_scenarios())
    assert short["impact"] == 0 and enough["impact"] == pytest.approx(20.0)


def test_web_page_and_python_send_the_same_messages(wasm):
    setup = load_scenarios()
    cases = [(dict(name="a", kind="hard", ego_kmh=v, lead_kmh=lead, gap_m=gap, **extra), None)
             for v, lead, gap, extra in [
                 (50, 0, 60, {}), (30, 0, 20, {}), (90, 0, 100, {}), (60, 20, 45, {}), (50, 0, 12, {}),
                 (50, 50, 15, dict(lead_decel=6.0, lead_brakes_at_s=1.0)),
                 (70, 70, 40, dict(lead_decel=8.0, lead_brakes_at_s=1.0))]]
    cases += [(cases[0][0], (kind, 1500)) for kind in FAULTS]
    snow = setup | {"vehicle": setup["vehicle"] | {"max_decel": 3.0, "grip_known": True}}
    results = in_browser_code(wasm, [
        dict(scenario=s, options=dict(fault=f and dict(kind=f[0], start_ms=f[1]))) for s, f in cases], setup)
    results += in_browser_code(wasm, [dict(scenario=cases[0][0], options=dict(maxDecel=3.0, gripKnown=True))], snow)
    for (scenario, fault), web in zip(cases + [(cases[0][0], None)], results):
        python = run(scenario, snow if web is results[-1] else setup, fault=fault and FAULTS[fault[0]](fault[1]), noise=False)
        assert web["frames"] == [[t, f.can_id, f.data.hex()] for t, f in python.received], (scenario, fault)
        assert web["status"] == [f.data.hex() for _, f in python.status], (scenario, fault)
        assert web["impact"] == pytest.approx(python.impact_kmh)
        assert (web["warn"], web["brake"]) == (python.first_warn_s, python.first_brake_s)
