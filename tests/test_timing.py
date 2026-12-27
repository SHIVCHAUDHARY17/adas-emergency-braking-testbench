import pytest
from nuscenes.nuscenes import NuScenes

from brakeguard.data.timing import scene_timing


def test_offsets_speed_and_shift(fake_nuscenes):
    nusc = NuScenes(version="v1.0-mini", dataroot=str(fake_nuscenes), verbose=False)
    result = scene_timing(nusc, nusc.scene[0])
    assert result.samples == 2
    assert result.mean_abs_ms == pytest.approx(22.0)
    assert result.max_abs_ms == pytest.approx(32.0)
    assert result.top_speed_kmh == pytest.approx(36.0)
    assert result.worst_shift_m == pytest.approx(0.32)
