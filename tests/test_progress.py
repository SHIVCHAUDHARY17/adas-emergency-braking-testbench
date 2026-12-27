import time
from types import SimpleNamespace

from brakeguard.bench import progress


def double(scene):
    return scene.value * 2


SCENES = [SimpleNamespace(name=f"s{i}", value=i) for i in range(5)]


def test_long_run_continues_and_notices_new_code(tmp_path, monkeypatch):
    store = tmp_path / "run.pkl"
    assert progress.for_all_scenes(double, SCENES, store, until=time.time() - 1) is None
    everything = {f"s{i}": 2 * i for i in range(5)}
    assert progress.for_all_scenes(double, SCENES[:2], store) == {"s0": 0, "s1": 2}
    assert progress.for_all_scenes(double, SCENES, store, batch=2) == everything
    # Finished scenes are not calculated again, unless the code has changed.
    changed = [SimpleNamespace(name=s.name, value=100) for s in SCENES]
    assert progress.for_all_scenes(double, changed, store) == everything
    monkeypatch.setattr(progress, "code_version", lambda: "new")
    assert set(progress.for_all_scenes(double, changed, store).values()) == {200}
