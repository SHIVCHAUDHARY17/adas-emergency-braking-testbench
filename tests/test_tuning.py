"""Measuring and tuning with an independent tool: pyxcp and pya2l are not part of this project."""
import struct
import time

import pytest

from brakeguard.bench.tuning import CarOnBus, pack
from brakeguard.calibration import ANSWER, REQUEST, key, limits, values
from brakeguard.config import PROJECT_ROOT

pytest.importorskip("pyxcp")
from pyxcp.config import create_application_from_config, set_application  # noqa: E402
from pyxcp.daq_stim import DaqList, DaqOnlinePolicy  # noqa: E402
from pyxcp.master import Master  # noqa: E402
from pyxcp.types import XcpResponseError  # noqa: E402

LIMITS, VALUES = {i.name: i for i in limits()}, {i.name: i for i in values()}


class Tool:
    """The tool as an engineer uses it: read, unlock, change, switch the page."""

    def __init__(self, channel, policy=None):
        self.app = create_application_from_config({
            "Transport": {"CAN": dict(interface="virtual", channel=channel, can_id_master=REQUEST, can_id_slave=ANSWER)},
            "General": dict(disable_error_handling=True)}, log_level=50)
        self.app.transport.timeout = 2.0
        set_application(self.app)
        self.policy = policy() if policy else None
        self.xcp = Master("can", config=self.app, policy=self.policy)

    def __enter__(self):
        self.xcp.__enter__()
        return self

    def __exit__(self, *a):
        return self.xcp.__exit__(*a)

    def read(self, item):
        return struct.unpack(item.layout, self.xcp.shortUpload(4, item.address))[0]

    def write(self, name, value):
        self.xcp.setMta(LIMITS[name].address)
        self.xcp.download(pack(value, LIMITS[name].whole))

    def unlock(self):
        seed = self.xcp.getSeed(0, 1)
        number = struct.unpack("<I", bytes(seed.seed)[:4])[0]
        self.xcp.unlock(4, struct.pack("<I", key(number)))


@pytest.fixture
def car(request):
    with CarOnBus(f"xcp-{request.node.name}") as c:
        c.channel = f"xcp-{request.node.name}"
        yield c


def until(condition, seconds=3.0):
    end = time.monotonic() + seconds
    while not condition() and time.monotonic() < end:
        time.sleep(0.01)
    assert condition()


def test_connect_and_read(car):
    car.speed = 13.89
    until(lambda: car.now > 200)
    with Tool(car.channel) as tool:
        tool.xcp.connect()
        assert tool.xcp.slaveProperties.maxCto == 8 and tool.xcp.slaveProperties.supportsCalpag
        assert tool.xcp.identifier(1) == "brakeguard"
        assert tool.read(LIMITS["brake_threshold"]) == 6.0
        assert tool.read(LIMITS["radar_timeout_ms"]) == 250
        assert tool.read(VALUES["speed"]) == pytest.approx(13.89, abs=0.006)
        assert tool.xcp.getStatus().resourceProtectionStatus.calpag
        tool.xcp.disconnect()


def test_tune_a_limit_like_an_engineer(car):
    """At 6 m/s2 the car only warns. The engineer stops, lowers the limit to 4, and drives again: now it brakes."""
    drive = dict(speed=15.0, gap=26.0)                        # needs 5.3 m/s2
    vars(car).update(drive)
    until(lambda: car.status and car.status["Decision"] == 1)
    with Tool(car.channel) as tool:
        tool.xcp.connect()
        tool.unlock()
        tool.xcp.setCalPage(0x02, 0, 1)                       # the tool looks at page 1
        tool.write("brake_threshold", 4.0)
        assert tool.read(LIMITS["brake_threshold"]) == 4.0
        with pytest.raises(XcpResponseError):                 # refused while driving
            tool.xcp.setCalPage(0x01, 0, 1)
        time.sleep(0.2)
        assert car.status["Decision"] == 1
        car.speed, car.gap = 0.0, None
        until(lambda: car.status["Decision"] == 0)
        time.sleep(0.1)
        tool.xcp.setCalPage(0x01, 0, 1)                       # the function uses page 1
        vars(car).update(drive)
        until(lambda: car.status["Decision"] == 2)
        car.speed, car.gap = 0.0, None
        until(lambda: car.status["Decision"] == 0)
        time.sleep(0.1)
        tool.xcp.setCalPage(0x01, 0, 0)                       # back to the original
        vars(car).update(drive)
        until(lambda: car.status["Decision"] == 1)
        time.sleep(0.3)
        assert car.status["Decision"] == 1


def test_record_values_every_10_ms(car):
    class Record(DaqOnlinePolicy):
        def initialize(self):
            self.rows = []

        def on_daq_list(self, daq_list, timestamp0, timestamp1, payload):
            self.rows.append(dict(zip([h[0] for h in self.daq_lists[daq_list].headers], payload)))

        def finalize(self):
            pass

    names = ["time_ms", "speed", "gap", "needed_decel", "decision"]
    kind = lambda i: "U32" if i.whole else "F32"
    lists = [DaqList(name="drive", event_num=0, stim=False, enable_timestamps=False, priority=0, prescaler=2,
                             measurements=[(n, VALUES[n].address, 0, kind(VALUES[n])) for n in names])]
    car.speed, car.gap = 10.0, 40.0
    until(lambda: car.now > 200)
    with Tool(car.channel, lambda: Record(lists)) as tool:
        record = tool.policy
        tool.xcp.connect()
        record.setup()
        record.start()
        time.sleep(1.0)
        record.stop()
        tool.xcp.disconnect()
    rows = record.rows
    assert 40 <= len(rows) <= 60                              # every 20 ms, because the prescaler is 2
    times = [r["time_ms"] for r in rows]
    assert {b - a for a, b in zip(times, times[1:])} == {20}
    for r in rows:
        assert set(r) == set(names) and r["decision"] == 0
        assert r["speed"] == pytest.approx(10.0) and r["gap"] == pytest.approx(40.0, abs=0.021)
        assert r["needed_decel"] == pytest.approx(100 / (2 * (r["gap"] - 1 - 2.5)), rel=1e-3)


def test_a2l_file_is_current_and_readable(tmp_path):
    from scripts.build_a2l import text
    file = PROJECT_ROOT / "can" / "brakeguard.a2l"
    assert file.read_text(encoding="utf-8") == text()
    pya2l = pytest.importorskip("pya2l")
    from pya2l import model
    copy = tmp_path / "brakeguard.a2l"
    copy.write_text(text(), encoding="utf-8")
    session = pya2l.DB().import_a2l(str(copy), in_memory=True)
    found = {c.name: (c.address, c.lowerLimit, c.upperLimit) for c in session.query(model.Characteristic)}
    assert found == {i.name: (i.address, pytest.approx(i.low), pytest.approx(i.high)) for i in limits()}
    assert {m.name: m.ecu_address.address for m in session.query(model.Measurement)} == {i.name: i.address for i in values()}
