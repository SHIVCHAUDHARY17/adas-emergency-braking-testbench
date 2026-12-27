import shutil
import subprocess
import sys
from pathlib import Path

SCRIPT = Path(__file__).resolve().parents[1] / "scripts" / "check_data.py"


def run(root):
    return subprocess.run([sys.executable, str(SCRIPT), "--data", str(root)], capture_output=True, text=True)


def test_complete_dataset_passes(fake_nuscenes):
    result = run(fake_nuscenes)
    assert result.returncode == 0, result.stderr
    assert "4/6" in result.stdout  # the unreliable radar point is dropped in both samples
    assert "36.0" in result.stdout


def test_empty_folder_is_reported(fake_nuscenes):
    shutil.rmtree(fake_nuscenes / "samples")
    (fake_nuscenes / "samples").mkdir()
    result = run(fake_nuscenes)
    assert result.returncode == 1
    assert "samples" in result.stdout
