"""Long runs over many scenes: save the progress, and continue later."""
import hashlib
import pickle
import time
from collections.abc import Callable
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

from brakeguard.config import PROJECT_ROOT
from brakeguard.controller import build_library

# Everything that can change a result. The report and the web page cannot.
SOURCES = ("controller/src/aeb.c", "configs/controller.yaml", "configs/scenarios.yaml", "can/brakeguard.dbc",
           "src/brakeguard/data", "src/brakeguard/tracking", "src/brakeguard/can_io/codec.py",
           "src/brakeguard/bench/what_if.py", "src/brakeguard/bench/replay.py", "src/brakeguard/bench/real_driving.py")


def code_version() -> str:
    """Short text that changes with every change of the code or the limits."""
    digest = hashlib.sha256()
    for name in SOURCES:
        path = PROJECT_ROOT / name
        for file in sorted(path.glob("*.py")) if path.is_dir() else [path]:
            digest.update(file.read_bytes().replace(b"\r\n", b"\n"))
    return digest.hexdigest()[:10]


def for_all_scenes(work: Callable, scenes: list, store: Path, until: float = float("inf"), extra: str = "",
                   batch: int = 40, workers: int = 4) -> dict | None:
    """work(scene) for every scene, by name. Returns None if the time was over before the end."""
    build_library()  # once, before the workers start
    version = code_version() + extra
    saved = pickle.loads(store.read_bytes()) if store.exists() else {}
    done = saved["done"] if saved.get("version") == version else {}
    todo = [s for s in scenes if s.name not in done]
    with ProcessPoolExecutor(workers) as pool:
        for i in range(0, len(todo), batch):
            if time.time() > until:
                print(f"{store.stem}: {len(done)} of {len(scenes)} scenes. Run again to continue.")
                return None
            part = todo[i:i + batch]
            done.update(zip([s.name for s in part], pool.map(work, part, chunksize=2)))
            store.write_bytes(pickle.dumps(dict(version=version, done=done)))
    return done
