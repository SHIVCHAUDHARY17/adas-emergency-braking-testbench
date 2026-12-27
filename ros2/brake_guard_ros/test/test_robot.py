"""The real node with real topics: a small simulated robot drives towards a wall."""
import json
import tempfile
import unittest
from pathlib import Path

import launch
import launch_testing
import launch_testing.actions
from launch_ros.actions import Node

RESULT = Path(tempfile.mkdtemp()) / "result.json"
CONFIG = Path(__file__).resolve().parents[1] / "config" / "robot.yaml"


def generate_test_description():
    guard = Node(package="brake_guard_ros", executable="brake_guard", name="brake_guard", parameters=[str(CONFIG)])
    robot = Node(package="brake_guard_ros", executable="robot_sim.py", name="robot_sim",
                 parameters=[dict(scenario="wall", guarded=True, result_file=str(RESULT))])
    return launch.LaunchDescription([guard, robot, launch_testing.actions.ReadyToTest()]), dict(robot=robot)


class TestRobot(unittest.TestCase):
    def test_stops_before_the_wall(self, proc_info, robot):
        proc_info.assertWaitForShutdown(process=robot, timeout=60)
        result = json.loads(RESULT.read_text())
        self.assertFalse(result["crash"])
        self.assertGreater(result["driven_m"], 2.0)
        self.assertGreater(result["closest_m"], 0.1)
        self.assertAlmostEqual(result["final_speed"], 0.0, places=2)
        self.assertIn("way is blocked", result["states"][-1][1])


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    def test_everything_ended_well(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info)
