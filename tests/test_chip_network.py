"""The radar network on the simulated chip must give the same answers as on the PC, bit by bit."""
import importlib.util

import numpy as np
import pytest

from brakeguard.bench.chip_network import checksum, flash_content, on_chip, on_pc
from brakeguard.bench.virtual_ecu import find_renode
from brakeguard.learning.radar_net import WEIGHTS, RadarNet
from brakeguard.learning.whole_numbers import to_whole_numbers
from tests.test_radar_net import made_up_scene
from brakeguard.learning.radar_points import mark_scene

needs_chip = pytest.mark.skipif(find_renode() is None or importlib.util.find_spec("ziglang") is None,
                                reason="needs Renode and ziglang")


@pytest.fixture(scope="module")
def network():
    scene = mark_scene(*made_up_scene())
    weights = np.random.default_rng(5).normal(0, 0.3, WEIGHTS).astype(np.float32)
    net = RadarNet()
    net.add(scene.points[scene.measurement(0)], 0.0, 10.0, 0.0)
    return scene, weights, to_whole_numbers(weights, *net.inputs())


@needs_chip
@pytest.mark.parametrize("version", ["float", "8 bits"])
def test_same_answers_on_the_chip(network, tmp_path, version):
    from scripts.build_firmware import build_network
    scene, weights, small = network
    sums, instructions = on_chip(build_network(), flash_content(scene, 6, weights, small, version), tmp_path, 0.6)
    used = weights if version == "float" else small
    assert sums == on_pc(scene, 6, used)
    assert len(set(sums)) == 6 and (instructions > 10_000).all()
    # The comparison can fail: one weight a little different.
    if version == "float":
        used = weights.copy()
        used[-1] += 0.01
        assert not set(sums) & set(on_pc(scene, 6, used))


def test_checksum_notices_one_bit():
    """The first two values are published test values of FNV-1a."""
    assert checksum(np.frombuffer(b"", np.uint8)) == 0x811C9DC5
    assert checksum(np.frombuffer(b"a", np.uint8)) == 0xE40C292C
    assert checksum(np.array([1, 2], np.int32)) != checksum(np.array([1, 3], np.int32))


def test_too_many_measurements_are_refused(network, tmp_path):
    with pytest.raises(ValueError, match="do not fit"):
        on_chip(tmp_path / "x.elf", bytes(1024 * 1024 + 1), tmp_path, 1)


@needs_chip
def test_points_beside_the_road_are_left_out(network, tmp_path):
    """Half of the posts are moved far away. The chip and the PC must leave out the same points."""
    from dataclasses import replace
    from scripts.build_firmware import build_network
    scene, weights, small = network
    points = scene.points.copy()
    points[5::2, 1] *= 2.5                       # from 6 m to 15 m
    scene = replace(scene, points=points)
    sums, less = on_chip(build_network(), flash_content(scene, 6, weights, small, "8 bits", False), tmp_path, 0.6)
    assert sums == on_pc(scene, 6, small, False) and sums != on_pc(scene, 6, small)
    _, every = on_chip(build_network(), flash_content(scene, 6, weights, small, "8 bits"), tmp_path, 0.6)
    assert less.sum() < 0.9 * every.sum()


def test_same_limit_in_c_and_python():
    import inspect
    import re
    from brakeguard.bench.chip_network import MAX_SIDE_M
    from brakeguard.config import PROJECT_ROOT
    from brakeguard.perception.radar_tracks import usable
    header = (PROJECT_ROOT / "neural" / "radar_net.h").read_text(encoding="utf-8")
    assert float(re.search(r"RN_MAX_SIDE_M ([0-9.]+)f", header).group(1)) == MAX_SIDE_M
    assert inspect.signature(usable).parameters["max_side_m"].default == MAX_SIDE_M
