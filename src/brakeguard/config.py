"""Reads configs/data.yaml."""
from pathlib import Path

import yaml

PROJECT_ROOT = Path(__file__).resolve().parents[2]


def load_data_config(path: Path | None = None) -> tuple[Path, str]:
    """Return the nuScenes folder and the dataset version."""
    path = path or PROJECT_ROOT / "configs" / "data.yaml"
    config = yaml.safe_load(path.read_text(encoding="utf-8"))
    root = Path(config["nuscenes_root"])
    if not root.is_absolute():
        root = (PROJECT_ROOT / root).resolve()
    return root, config["version"]
