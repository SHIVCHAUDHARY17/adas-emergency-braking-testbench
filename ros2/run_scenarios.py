"""Drives the simulated robot through all scenarios, with and without the guard. Writes docs/robot.json.

Needs ROS 2 and a finished colcon build (source install/setup.bash first). About 3 minutes, in real time.
"""
import json
import os
import signal
import subprocess
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
CONFIG = ROOT / "ros2" / "brake_guard_ros" / "config" / "robot.yaml"
SCENARIOS = ["wall", "person", "person_late", "corridor", "curve", "blind", "silent", "no_camera"]


def drive(scenario: str, guarded: bool, number: int) -> dict:
    environment = os.environ | {"ROS_DOMAIN_ID": str(20 + number), "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST"}
    with tempfile.TemporaryDirectory() as folder:
        out = Path(folder) / "result.json"
        guard = None
        if guarded:
            guard = subprocess.Popen(["ros2", "run", "brake_guard_ros", "brake_guard", "--ros-args", "--params-file",
                                      str(CONFIG)], env=environment, stderr=subprocess.DEVNULL, start_new_session=True)
        try:
            subprocess.run(["ros2", "run", "brake_guard_ros", "robot_sim.py", "--ros-args", "-p", f"scenario:={scenario}",
                            "-p", f"guarded:={str(guarded).lower()}", "-p", f"result_file:={out}"],
                           env=environment, stderr=subprocess.DEVNULL, timeout=60, check=True)
        finally:
            if guard:
                os.killpg(guard.pid, signal.SIGINT)
                guard.wait(10)
        return json.loads(out.read_text())


def as_expected(r: dict, impact_without: float | None) -> bool:
    """stop: stands without a crash. drive: never stops. go on: stops, then drives on.
    slower: cannot be avoided, but the impact must be slower."""
    if r["expect"] == "slower":
        return not r["crash"] or r["impact_speed"] < impact_without
    speeds = [row[3] for row in r["trace"]]
    stopped = next((i for i, v in enumerate(speeds) if i > 15 and v < 0.01), None)
    if r["crash"]:
        return False
    if r["expect"] == "stop":
        return r["final_speed"] < 0.01
    if r["expect"] == "drive":
        return stopped is None
    return stopped is not None and max(speeds[stopped:]) > 0.5


def main() -> int:
    rows = []
    for number, scenario in enumerate(SCENARIOS):
        with_guard = drive(scenario, True, 2 * number)
        without = drive(scenario, False, 2 * number + 1)
        with_guard |= dict(passed=as_expected(with_guard, without["impact_speed"]), crash_without=without["crash"],
                           impact_without=without["impact_speed"])
        rows.append(with_guard)
        crash = f"crash at {without['impact_speed']:.2f} m/s" if without["crash"] else "no crash"
        print(f"{'PASS' if with_guard['passed'] else 'FAIL'}  {with_guard['text']:<42} closest {max(with_guard['closest_m'], 0):.2f} m, "
              f"{'impact %.2f m/s, ' % with_guard['impact_speed'] if with_guard['crash'] else ''}"
              f"without the guard: {crash}  {[s for _, s in with_guard['states']]}", flush=True)
    (ROOT / "docs" / "robot.json").write_text(json.dumps(rows, indent=1), encoding="utf-8")
    return 0 if all(r["passed"] for r in rows) else 1


if __name__ == "__main__":
    raise SystemExit(main())
