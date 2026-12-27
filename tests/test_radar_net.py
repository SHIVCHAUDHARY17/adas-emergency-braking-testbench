"""The neural network in C, its training data, and the training itself."""
import io
import tarfile

import numpy as np
import pytest

from brakeguard.data.label_tables import SceneLabels
from brakeguard.learning.radar_net import HIDDEN, KINDS, NEAR, NEIGHBOURS, OWN, POINTS, WEIGHTS, RadarNet
from brakeguard.learning.radar_points import (OTHER, UNSURE, VEHICLE, RadarScene, answers, load, mark_scene, radar_files,
                                              read_points, save)
from brakeguard.perception.fusion import object_scores
from brakeguard.perception.radar_tracks import RadarTracker
from tests.conftest import radar_file


def some_points(rng, n=40):
    return np.column_stack([rng.uniform(1, 60, n), rng.uniform(-8, 8, n), rng.uniform(-5, 30, n),
                            rng.normal(0, 5, n), rng.normal(0, 1, n), rng.integers(0, KINDS, n)]).astype(np.float32)


def one_hot(kind):
    return [float(k == kind) for k in range(KINDS)]


def slow_inputs(measurements):
    """The same as the C code, written a second time in Python. measurements: (points, dt, speed, turn), oldest first."""
    clouds = []
    for points, dt, speed, turn in measurements:
        a = turn * dt
        moved = np.array([speed * dt * np.cos(a / 2), speed * dt * np.sin(a / 2)])
        back = np.array([[np.cos(a), np.sin(a)], [-np.sin(a), np.cos(a)]])
        older = [(np.column_stack([(p[:, :2] - moved) @ back.T, p[:, 2], p[:, 3:5] @ back.T, p[:, 5]]), age + dt)
                 for p, age in clouds]
        clouds = [(points.astype(float), 0.0)] + older[:3]
    newest, own, near = clouds[0][0], [], []
    for x, y, rcs, vx, vy, kind in newest:
        own.append([x / 50, y / 10, rcs / 20, vx / 10, vy / 10, *one_hot(kind)])
        near.append([[(p[0] - x) / 2.5, (p[1] - y) / 2.5, age / 0.25, p[2] / 20, p[3] / 10, p[4] / 10, (p[3] - vx) / 2,
                      *one_hot(p[5])]
                     for cloud, age in clouds for p in cloud if np.hypot(p[0] - x, p[1] - y) <= 2.5][:NEIGHBOURS])
    return np.array(own), near


def slow_scores(weights, own, near):
    layers, at = [], 0
    for inputs, outputs in ((NEAR, HIDDEN), (HIDDEN, HIDDEN), (OWN + HIDDEN, HIDDEN), (HIDDEN, 1)):
        size = (inputs + 1) * outputs
        layers.append(weights[at:at + size].reshape(outputs, inputs + 1).astype(float))
        at += size
    apply = lambda w, v: v @ w[:, :-1].T + w[:, -1]
    result = []
    for o, n in zip(own, near):
        around = np.maximum(apply(layers[1], np.maximum(apply(layers[0], np.array(n)), 0)), 0).max(axis=0)
        result.append(apply(layers[3], np.maximum(apply(layers[2], np.concatenate([o, around])), 0))[0])
    return np.array(result)


@pytest.fixture
def drive():
    rng = np.random.default_rng(4)
    return [(some_points(rng), 0.077, speed, turn) for speed, turn in ((0, 0), (10, 0.3), (12, -0.2), (15, 0.1), (14, 0.4))]


def test_c_code_and_second_version_in_python_agree(drive):
    weights = np.random.default_rng(1).normal(0, 0.3, WEIGHTS).astype(np.float32)
    net = RadarNet(weights)
    for measurement in drive:
        net.add(*measurement)
    own, near = slow_inputs(drive)
    c_own, c_near, found = net.inputs()
    assert c_own == pytest.approx(own, abs=1e-5)
    assert found.tolist() == [len(n) for n in near]
    assert found.max() > 3  # otherwise this test would say little
    for got, count, expected in zip(c_near, found, near):
        assert got[:count] == pytest.approx(np.array(expected), abs=1e-4)
    assert net.scores() == pytest.approx(slow_scores(weights, own, near), abs=1e-3)


def test_standing_object_stays_at_its_place_while_we_drive_a_curve():
    """The older point must lie exactly on the new one, although the car moved and turned."""
    speed, turn, dt = 15.0, 0.5, 0.08
    radius, angle = speed / turn, turn * dt
    ahead, aside = radius * np.sin(angle), radius * (1 - np.cos(angle))
    x, y = 20 - ahead, 3 - aside
    now = [np.cos(angle) * x + np.sin(angle) * y, -np.sin(angle) * x + np.cos(angle) * y]
    net = RadarNet()
    net.add(np.array([[20, 3, 5, 0, 0, 1]]), 0.0, speed, turn)
    net.add(np.array([[*now, 5, 0, 0, 1]]), dt, speed, turn)
    _, near, found = net.inputs()
    assert found[0] == 2
    assert near[0, 1, :2] == pytest.approx([0, 0], abs=1e-3)


def test_too_many_points_and_no_points():
    net = RadarNet(np.zeros(WEIGHTS))
    net.add(np.tile(some_points(np.random.default_rng(0)), (5, 1)), 0.1, 0, 0)
    assert net.count == len(net.scores()) == POINTS
    net.add(np.empty((0, 6)), 0.1, 0, 0)
    assert len(net.scores()) == 0


def test_wrong_number_of_weights_is_refused():
    for wrong in (np.zeros(10), b"123"):
        with pytest.raises(ValueError, match="weights"):
            RadarNet(wrong)


def slow_scores_8bit(data, own, near):
    """The 8-bit network a second time in Python, straight from the description in radar_net8.h."""
    floats, whole = np.frombuffer(data, "<f4", NEAR + OWN + 1), np.frombuffer(data, "<i4", 6 * HIDDEN + 1, 4 * (NEAR + OWN + 1))
    small, sizes, w = np.frombuffer(data, "i1", offset=4 * (NEAR + OWN + 1 + 6 * HIDDEN + 1)).astype(int), [], []
    for outputs, inputs in ((HIDDEN, NEAR), (HIDDEN, HIDDEN), (HIDDEN, OWN + HIDDEN), (1, HIDDEN)):
        at = sum(sizes)
        w.append(small[at:at + outputs * inputs].reshape(outputs, inputs))
        sizes.append(outputs * inputs)
    assert sum(sizes) == len(small)
    offset, factor = whole[:-1].reshape(3, 2, HIDDEN).transpose(1, 0, 2).astype(object)
    nearest = lambda v: int(np.sign(v) * np.floor(abs(v) + 0.5))
    first = lambda values, steps: [max(-127, min(127, nearest(float(v) * float(s)))) for v, s in zip(values, steps)]
    layer = lambda n, v: [min(127, (max(int(sum(a * b for a, b in zip(row, v))) + o, 0) * f + 2**30) // 2**31)
                          for row, o, f in zip(w[n].tolist(), offset[n], factor[n])]
    result = []
    for o, points in zip(own, near):
        around = np.max([layer(1, layer(0, first(p, floats[:NEAR]))) for p in points], axis=0).tolist()
        last = layer(2, first(o, floats[NEAR:NEAR + OWN]) + around)
        result.append(int(np.dot(w[3][0], last)) + int(whole[-1]))
    return np.array(result) * float(floats[-1])


def test_8bit_version_and_second_version_in_python_agree(drive):
    from brakeguard.learning.whole_numbers import to_whole_numbers
    weights = np.random.default_rng(2).normal(0, 0.3, WEIGHTS).astype(np.float32)
    net = RadarNet(weights)
    for measurement in drive:
        net.add(*measurement)
    own, near, found = net.inputs()
    data = to_whole_numbers(weights, own, near, found)
    small = RadarNet(data)
    for measurement in drive:
        small.add(*measurement)
    points = [n[:k] for n, k in zip(near, found)]
    assert small.scores() == pytest.approx(slow_scores_8bit(data, own, points), rel=1e-6, abs=1e-6)
    assert np.corrcoef(small.scores(), net.scores())[0, 1] > 0.99
    assert len(data) < 4 * WEIGHTS / 3


def test_values_that_are_too_large_are_cut_off(drive):
    """A very strong reflection must not turn into a negative number."""
    from brakeguard.learning.whole_numbers import to_whole_numbers
    weights = np.random.default_rng(2).normal(0, 0.3, WEIGHTS).astype(np.float32)
    net = RadarNet(weights)
    net.add(*drive[0])
    small = RadarNet(to_whole_numbers(weights, *net.inputs()))
    scores = []
    for rcs in (1e3, 1e6, -1e3, -1e6):
        small.add(np.array([[20, 0, rcs, 0, 0, 1]]), 10.0, 100.0, 0.0)  # far away from the older points
        scores.append(float(small.scores()[0]))
    assert scores[0] == scores[1] and scores[2] == scores[3] and scores[0] != scores[2]


def test_points_are_marked_by_the_vehicle_box():
    vehicle, size = np.array([[20.0, 2.0, np.pi / 2]]), np.array([[2.0, 5.0]])  # stands across: 2 m deep, 5 m wide
    points = np.zeros((5, 6))
    points[:, :2] = [[20, 2], [20, 4.9], [21.4, 2], [22.0, 2], [20, 7]]
    assert answers(points, vehicle, size).tolist() == [VEHICLE, VEHICLE, VEHICLE, UNSURE, OTHER]
    assert answers(points, np.empty((0, 3)), np.empty((0, 2))).tolist() == [OTHER] * 5


def test_radar_files_are_read_from_the_archive(tmp_path):
    raw = radar_file([(20, 1, 0), (30, 0, 1), (40, 0, 4)])  # state 1 is not valid
    archive = tmp_path / "part.tgz"
    with tarfile.open(archive, "w:gz") as tar:
        for name in ("samples/RADAR_FRONT/n1__RADAR_FRONT__1500000000000001.pcd",
                     "samples/RADAR_FRONT_LEFT/n1__RADAR_FRONT_LEFT__1500000000000002.pcd", "samples/readme.txt"):
            info = tarfile.TarInfo(name)
            info.size = len(raw)
            tar.addfile(info, io.BytesIO(raw))
    [(time, content)] = radar_files([archive])
    assert time == 1500000000000001
    assert read_points(content)[:, 0].tolist() == [20, 40]
    with pytest.raises(ValueError, match="cut off"):
        read_points(raw[:-40])


def made_up_scene(seed=0, n=30):
    """We follow a car 20 m ahead at 10 m/s. Beside the road stand posts that reflect just as strongly."""
    rng, start = np.random.default_rng(seed), 1_500_000_000.0
    time = start + 0.08 * np.arange(n)
    ego = np.column_stack([time, 10 * (time - start), 0 * time, 0 * time])
    samples = start + 0.5 * np.arange(6)
    objects = np.array([[k, 7, 10 * (t - start) + 3.4 + 20 + 2.5, 0, 0, 2, 5] for k, t in enumerate(samples)])
    labels = SceneLabels(f"made-up-{seed}", samples, ego, objects, radar_x=3.4)
    clouds = {}
    for t in time:
        car = np.column_stack([20 + rng.uniform(0, 1, 4), rng.uniform(-0.8, 0.8, 4), np.full(4, 10), np.full(4, 10.0),
                               np.zeros(4), np.zeros(4)])
        posts = np.column_stack([rng.uniform(5, 60, 12), rng.choice([-6, 6], 12), np.full(12, 10), np.zeros(12),
                                 np.zeros(12), np.ones(12)])
        clouds[int(round(t * 1e6))] = np.vstack([car, posts]).astype(np.float32)
    return labels, clouds


def test_scene_is_marked_and_saved(tmp_path):
    labels, clouds = made_up_scene()
    scene = mark_scene(labels, clouds)
    assert scene.answer.reshape(-1, 16)[:, :4].tolist() == [[VEHICLE] * 4] * 30
    assert not scene.answer.reshape(-1, 16)[:, 4:].any()
    save(tmp_path / "x.npz", [scene])
    [again] = load(tmp_path / "x.npz")
    assert again.name == scene.name and np.array_equal(again.points, scene.points)
    clouds.popitem()
    with pytest.raises(KeyError, match="1 of 30"):
        mark_scene(labels, clouds)


def test_time_without_labels_is_not_used():
    labels, clouds = made_up_scene()
    labels.sample_times[:] += 1.0  # labels start 1 s after the radar
    marks = mark_scene(labels, clouds).answer.reshape(-1, 16)
    assert (marks[:12] == UNSURE).all() and not (marks[14:] == UNSURE).all()


def test_the_tracker_smooths_the_answers():
    tracker, scores = RadarTracker(), (2.0, 2.0, -3.0)
    for n, score in enumerate(scores):
        tracks = tracker.update(0.1 * n, np.array([[20.0, 0.0, 0.0]]), 0.0, np.array([score]))
    assert tracks[0].vehicle == pytest.approx(0.5)


def test_object_gets_the_average_of_its_points():
    class Fake:
        def add(self, points, *_):
            self.count, self.points = len(points), points

        def scores(self):
            return self.points[:, 2]  # the reflection as the answer

    cloud = np.zeros((18, 5))
    cloud[0], cloud[1], cloud[5] = [20, 20.5, 40, 50, -5], [0, 0.2, 1, 45, 0], [1, 3, -4, 9, 9]
    from brakeguard.perception.radar_tracks import usable_points
    assert object_scores(Fake(), cloud, usable_points(cloud), 0.1, 0, 0).tolist() == [2, -4]


def test_training_learns_and_c_code_gives_the_same_answers():
    torch = pytest.importorskip("torch")
    from brakeguard.learning.training import measure, scene_inputs, scene_scores, small_version, train
    scenes = [mark_scene(*made_up_scene(seed)) for seed in range(3)]
    model = train(scenes[:2], epochs=15, batch=64)
    test, weights = scenes[2], model.flat_weights()
    assert weights.shape == (WEIGHTS,)
    in_c = scene_scores(test, weights)
    own, near, found, vehicle = scene_inputs(test)
    in_torch = model(torch.from_numpy(own), torch.from_numpy(near), torch.from_numpy(found)).detach().numpy()
    assert in_c == pytest.approx(in_torch, abs=1e-3)
    in_8bit = scene_scores(test, small_version(weights, scenes[:2]))
    result = measure(test.points, in_c, in_8bit, test.answer == VEHICLE)["all"]
    assert result["network"] > 0.99 and result["found"] > 0.95
    assert result["network_8bit"] > 0.98 and result["same_answer"] > 0.98


def test_average_precision():
    pytest.importorskip("torch")
    from brakeguard.learning.training import average_precision
    yes = np.array([True, False, True, False])
    assert average_precision(np.array([4, 3, 2, 1]), yes) == pytest.approx((1 + 2 / 3) / 2)
    assert average_precision(np.array([4, 1, 3, 2]), yes) == 1


def test_mirrored_points_change_sides_only():
    pytest.importorskip("torch")
    from brakeguard.learning.training import mirrored
    points = some_points(np.random.default_rng(3))
    flipped = points * np.array([1, -1, 1, 1, -1, 1], dtype=np.float32)
    both = []
    for cloud in (points, flipped):
        net = RadarNet()
        net.add(cloud, 0.1, 0, 0)
        both.append(net.inputs())
    own, near = mirrored(both[0][0], both[0][1], np.ones(len(points), bool))
    assert own == pytest.approx(both[1][0])
    assert near == pytest.approx(both[1][1])
