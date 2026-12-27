"""The FMU, used by an independent simulation tool (FMPy), must behave exactly like the controller itself."""
import copy
import importlib.util
import platform
import shutil

import pytest

from brakeguard.bench.simulate import load_scenarios, run
from brakeguard.can_io.codec import CAMERA, EGO, RADAR, database, decode
from brakeguard.controller import load_limits

fmpy = pytest.importorskip("fmpy")
pytestmark = pytest.mark.skipif(importlib.util.find_spec("ziglang") is None, reason="needs the ziglang package")
runs_here = pytest.mark.skipif(
    (platform.system(), platform.machine()) not in (("Linux", "x86_64"), ("Windows", "AMD64")), reason="other computer")

IDS = {database().get_message_by_name(n).frame_id: n for n in (EGO, RADAR, CAMERA)}
# Signal in the CAN message -> input of the FMU
INPUTS = {"Speed": "speed", "Acceleration": "acceleration", "RoadGrip": "road_grip", "Gap": "gap",
          "ClosingSpeed": "closing_speed", "TargetValid": "target_valid", "VehicleAhead": "camera_sees_object", "Distance": "camera_distance"}
OUTPUTS = {"Decision": "decision", "Mode": "mode", "Faults": "faults", "BrakeRequest": "brake_request",
           "TimeToCollision": "time_to_collision"}


@pytest.fixture(scope="module")
def fmu(tmp_path_factory):
    from scripts.build_fmu import build
    return build(tmp_path_factory.mktemp("fmu") / "brakeguard.fmu")


class Unit:
    """One running FMU with access by name."""

    def __init__(self, fmu, start=0.0, **parameters):
        from fmpy.fmi2 import FMU2Slave
        self.description = fmpy.read_model_description(str(fmu))
        self.folder = fmpy.extract(str(fmu))
        self.variables = {v.name: v for v in self.description.modelVariables}
        self.slave = FMU2Slave(guid=self.description.guid, unzipDirectory=self.folder,
                               modelIdentifier=self.description.coSimulation.modelIdentifier)
        self.slave.instantiate()
        self.slave.setupExperiment(startTime=start)
        self.set(**parameters)
        self.slave.enterInitializationMode()
        self.slave.exitInitializationMode()
        self.time = start

    def set(self, **values):
        for name, value in values.items():
            v = self.variables[name]
            getattr(self.slave, f"set{v.type}")([v.valueReference], [value])

    def get(self, name):
        v = self.variables[name]
        return getattr(self.slave, f"get{v.type}")([v.valueReference])[0]

    def step(self, seconds=0.01):
        self.slave.doStep(self.time, seconds)
        self.time += seconds

    def close(self):
        self.slave.terminate()
        self.slave.freeInstance()
        shutil.rmtree(self.folder, ignore_errors=True)


@pytest.fixture
def unit(fmu):
    units = []

    def start(**settings):
        units.append(Unit(fmu, **settings))
        return units[-1]
    yield start
    for u in units:
        u.close()


def test_package_follows_the_standard(fmu):
    from fmpy.validation import validate_fmu
    assert validate_fmu(str(fmu)) == []
    assert set(fmpy.supported_platforms(str(fmu))) == {"win64", "linux64"}


@runs_here
def test_every_variable_has_its_own_place(unit):
    u = unit()
    limits = load_limits()
    assert all(u.get(name) == pytest.approx(value) for name, value in limits.items())
    for i, (name, v) in enumerate(u.variables.items()):
        u.set(**{name: i % 2 == 0 if v.type == "Boolean" else i})
    for i, (name, v) in enumerate(u.variables.items()):
        assert u.get(name) == (i % 2 == 0 if v.type == "Boolean" else i), name


@runs_here
@pytest.mark.parametrize("number", range(len(load_scenarios()["scenarios"])))
def test_same_answers_as_the_controller(unit, number):
    """Same drive for both, without latency, because the simulation tool would add that itself."""
    setup = copy.deepcopy(load_scenarios())
    setup["sensors"]["latency_ms"] = 0
    result = run(setup["scenarios"][number], setup)
    received = {}
    for now, frame in result.received:
        received.setdefault(now, []).append(frame)
    u = unit()
    for now, status in result.status:
        for frame in received.get(now, []):
            values = decode(frame)
            u.set(**{INPUTS[k]: v for k, v in values.items() if k in INPUTS})
        u.step()
        expected = decode(status)
        for signal, name in OUTPUTS.items():
            assert u.get(name) == pytest.approx(expected[signal], abs=1e-9), (now, name)
    assert len(result.status) > 50


def approach(u, seconds, gap=30.0, speed=15.0, step=0.01):
    """Drives towards a stopped car. Returns the first time of each decision."""
    first = {}
    for _ in range(round(seconds / step)):
        u.set(speed=speed, gap=gap, closing_speed=speed, target_valid=True, camera_sees_object=True)
        u.step(step)
        gap = max(gap - speed * step, 0.0)
        first.setdefault(u.get("decision"), u.time)
    return first


@runs_here
def test_missing_sensors_are_noticed(unit):
    u = unit()
    approach(u, 0.5, gap=100.0)
    assert u.get("mode") == 2 and u.get("faults") == 0
    u.set(camera_alive=False)
    approach(u, 0.5, gap=90.0)
    assert u.get("mode") == 1 and u.get("faults") == 2
    u.set(radar_alive=False)
    approach(u, 0.5, gap=80.0)
    assert u.get("mode") == 0 and u.get("faults") == 3


@runs_here
def test_limits_can_be_changed_before_the_start(unit):
    normal, late = approach(unit(), 2.0, gap=45.0), approach(unit(brake_threshold=8.0), 2.0, gap=45.0)
    assert normal[2] < late[2]


@runs_here
def test_large_steps_and_another_start_time(unit):
    """One step of 50 ms equals five steps of 10 ms with the same inputs."""
    small, large = unit(), unit(start=100.0)
    gap = 45.0
    for _ in range(40):
        for u in (small, large):
            u.set(speed=15.0, gap=gap, closing_speed=15.0, target_valid=True, camera_sees_object=True)
        for _ in range(5):
            small.step(0.01)
        large.step(0.05)
        gap = max(gap - 0.75, 0.0)
        assert [small.get(n) for n in OUTPUTS.values()] == [large.get(n) for n in OUTPUTS.values()]
    assert small.get("decision") == 2


@runs_here
def test_values_outside_the_can_range_are_limited(unit):
    u = unit()
    u.set(speed=float("nan"), acceleration=-1e9, road_grip=1e9, gap=1e9, closing_speed=1.0, target_valid=True)
    u.step()
    assert u.get("time_to_collision") == pytest.approx(655.35)   # 655.35 m / 1 m/s is too far to report
    u.set(gap=-5.0)
    for _ in range(10):
        u.step()
    assert u.get("time_to_collision") == 0


@runs_here
def test_reset_starts_from_the_beginning(unit):
    u = unit()
    first = approach(u, 2.0, gap=45.0)
    u.slave.reset()
    u.slave.setupExperiment(startTime=0.0)
    u.slave.enterInitializationMode()
    u.slave.exitInitializationMode()
    u.time = 0.0
    assert u.get("decision") == 0 and u.get("faults") == 0
    assert approach(u, 2.0, gap=45.0) == first
